"""Bounded weather queries and publisher-feed news search."""
import asyncio
from datetime import date, datetime, timedelta, timezone
from email.utils import parsedate_to_datetime
import json
import re
from urllib.error import URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen
from zoneinfo import ZoneInfo, ZoneInfoNotFoundError

from defusedxml import ElementTree
from nanobot.agent.tools.base import Tool, ToolResult

CHINANEWS = "https://www.chinanews.com.cn/rss/scroll-news.xml"
CCTV = "https://news.cctv.com/2019/07/gaiban/cmsdatainterface/page/news_1.jsonp"
CHINA = timezone(timedelta(hours=8))
DAY_TOKEN = r"今天|明天|后天|大后天|昨天|(?:过去|最近|近)[零一二两三四五六七八九十0-9]+天|近日|最近|\d{1,2}月\d{1,2}日"
FORECAST_CODES = {0:"晴", 1:"大致晴", 2:"间晴", 3:"阴", 45:"雾", 48:"雾",
                  51:"毛毛雨", 53:"毛毛雨", 55:"毛毛雨", 56:"冻毛毛雨", 57:"冻毛毛雨",
                  61:"小雨", 63:"中雨", 65:"大雨", 66:"冻雨", 67:"冻雨",
                  71:"小雪", 73:"中雪", 75:"大雪", 77:"雪粒", 80:"阵雨", 81:"阵雨",
                  82:"强阵雨", 85:"阵雪", 86:"阵雪", 95:"雷雨", 96:"雷雨伴冰雹", 99:"雷雨伴冰雹"}


def network_request(text):
    original = text.strip().strip("。！？?！ ")
    if re.search(r"假设|不要|举例|原理|怎么查询", original):
        return None
    clean = re.sub(r"^(?:请帮我|帮我|请问|请|帮忙|我想知道|告诉我|给我)", "", original)
    if any(mark in clean for mark in ("天气", "下雨", "气温", "天气预报")):
        day = re.search(r"大后天|后天|明天|今天|昨天|\d{1,2}月\d{1,2}日", clean)
        city = re.sub(DAY_TOKEN, "", clean)
        city = re.sub(r"(?:的)?(?:天气|下雨|气温|天气预报).*$", "", city)
        city = re.sub(r"^(?:查一下|查查|查询|查|搜一下|看看)", "", city)
        city = re.sub(r"(?:会不会|会|有|要不要|要|是|现在|当地)$", "", city).strip(" ，,的")
        if city in ("这里","本地","我这里"):
            city = ""
        return "get_weather", {"city":city, "day":day[0] if day else "今天"}
    if "新闻" in clean or re.search(r"^(?:查|搜).*(?:报道|资讯)$",clean):
        topic = re.sub(DAY_TOKEN,"",clean)
        topic = re.sub(r"^(?:查一下|查查|查询|查|搜一下|搜索|搜|看看|播报)", "", topic)
        topic = re.sub(r"(?:有什么|有哪些|有啥|最新|有关|关于|相关|的|新闻|报道|资讯|一下)", "", topic).strip()
        date_token = re.search(DAY_TOKEN, clean)
        return "search_news", {"topic":topic[:40], "period":date_token[0] if date_token else "最近"}
    return None


def fetch(url, **params):
    if params:
        url += "?" + urlencode(params)
    request = Request(url, headers={"User-Agent":"K1-voice-assistant/1.0"})
    with urlopen(request, timeout=5) as response:
        data = response.read(1500001)
    if len(data) > 1500000:
        raise ValueError("响应过大")
    return data


class Weather(Tool):
    name = "get_weather"
    description = "按城市和日期查询天气。"
    parameters = {"type":"object", "properties":{"city":{"type":"string"},"day":{"type":"string"}},
                  "required":["city","day"]}
    read_only = True

    async def execute(self, city, day):
        if not city:
            return "你想查哪个城市的天气？"
        if not re.fullmatch(r"[\w\-· ]{1,32}",city):
            return ToolResult.error("请重新说一下城市名称。")
        try:
            async with asyncio.timeout(9):
                locations = json.loads(await asyncio.to_thread(
                    fetch,"https://geocoding-api.open-meteo.com/v1/search",name=city,count=6,language="zh"))
                places = locations.get("results") or []
                if not places:
                    return ToolResult.error(f"没找到{city}，请说完整的城市名。")
                place = places[0]
                tz = ZoneInfo(place["timezone"])
                today = datetime.now(tz).date()
                offset = {"今天":0,"明天":1,"后天":2,"大后天":3,"昨天":-1}
                if day in offset:
                    wanted = today + timedelta(days=offset[day])
                else:
                    m,d = map(int,re.findall(r"\d+",day))
                    wanted = date(today.year,m,d)
                if day == "昨天" or not 0 <= (wanted-today).days <= 6:
                    return ToolResult.error("目前支持查询当地今天起七天内的预报。")
                data = json.loads(await asyncio.to_thread(
                    fetch,"https://api.open-meteo.com/v1/forecast",
                    latitude=place["latitude"], longitude=place["longitude"], timezone=place["timezone"],
                    daily="weather_code,temperature_2m_max,temperature_2m_min,precipitation_probability_max",
                    start_date=wanted.isoformat(),end_date=wanted.isoformat()))
                daily = data["daily"]
                conditions = FORECAST_CODES.get(daily["weather_code"][0],"天气状况暂无")
                low,high = daily["temperature_2m_min"][0],daily["temperature_2m_max"][0]
                rain = daily["precipitation_probability_max"][0]
                label = place.get("name",city)
                print(f"天气来源 Open-Meteo | {label} | {wanted.isoformat()} | {place['timezone']}",flush=True)
                say = f"{label}{wanted.month}月{wanted.day}日{conditions}"
                if low is not None and high is not None:
                    say += f"，气温{round(low)}到{round(high)}摄氏度"
                if rain is not None:
                    say += f"，最高降水概率百分之{rain}"
                return say+"。"
        except (OSError, ValueError, KeyError, IndexError, URLError, ZoneInfoNotFoundError, TimeoutError):
            return ToolResult.error("这次没查到天气，请稍后再试。")


def publisher_news(url):
    data = fetch(url)
    if url == CHINANEWS:
        root = ElementTree.fromstring(data)
        return [(i.findtext("title",""),"中国新闻网",parsedate_to_datetime(i.findtext("pubDate","")),
                 i.findtext("link",""),i.findtext("description","")) for i in root.findall("./channel/item")
                if i.findtext("pubDate")]
    text = data.decode().strip()
    if not text.startswith("news(") or not text.endswith(")"):
        raise ValueError("央视新闻响应格式异常")
    rows = json.loads(text[5:-1])["data"]["list"]
    return [(i["title"],"央视网",datetime.strptime(i["focus_date"],"%Y-%m-%d %H:%M:%S").replace(tzinfo=CHINA),
             i["url"],i.get("brief","")) for i in rows if i.get("focus_date")]


class News(Tool):
    name = "search_news"
    description = "按主题和时间查询中国新闻网及央视网的近期报道。"
    parameters = {"type":"object","properties":{"topic":{"type":"string"},"period":{"type":"string"}},
                  "required":["topic","period"]}
    read_only = True

    async def execute(self, topic, period):
        today = datetime.now().astimezone().date()
        first,last = today-timedelta(days=6),today
        if period == "今天":
            first = today
        elif period == "昨天":
            first = last = today-timedelta(days=1)
        elif re.fullmatch(r"\d{1,2}月\d{1,2}日",period):
            try:
                first = last = date(today.year,*map(int,re.findall(r"\d+",period)))
            except ValueError:
                return ToolResult.error("这个新闻日期无效。")
        elif match := re.search(r"(\d+)天",period):
            days = min(30,max(1,int(match[1])))
            first = today-timedelta(days=days-1)
        elif match := re.search(r"([一二两三四五六七八九十]+)天",period):
            from .tool_routing import number
            first = today-timedelta(days=max(1,number(match[1]))-1)
        try:
            async with asyncio.timeout(8):
                results = await asyncio.gather(*(asyncio.to_thread(publisher_news,url)
                                                for url in (CHINANEWS,CCTV)),return_exceptions=True)
        except TimeoutError:
            return ToolResult.error("新闻查询超时，请稍后再试。")
        if not any(isinstance(result,list) for result in results):
            return ToolResult.error("两家新闻源当前都查不到，请稍后再试。")
        entries = sorted((entry for r in results if isinstance(r,list) for entry in r),
                         key=lambda entry:entry[2],reverse=True)
        hits = []
        titles = set()
        for title,source,stamp,link,brief in entries:
            local = stamp.astimezone()
            if not first <= local.date() <= last or not title or title in titles:
                continue
            if topic and topic.casefold() not in (title+" "+brief).casefold():
                continue
            if not link.startswith("https://"):
                continue
            title = " ".join(title.split())[:150]
            titles.add(title)
            hits.append((title,source,local,link))
            if len(hits)==3:
                break
        if not hits:
            return f"在央视网和中国新闻网的近期列表里，没找到{topic or '该时段的'}匹配报道。"
        for title,source,local,link in hits:
            print(f"新闻 | {local:%Y-%m-%d %H:%M %Z} | {source} | {title} | {link}",flush=True)
        items = [f"{source}报道，{title[:60]}" for title,source,_,_ in hits[:2]]
        return "。".join(item.rstrip("。") for item in items)+"。"
