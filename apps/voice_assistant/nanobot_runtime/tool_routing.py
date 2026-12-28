"""Select and bind explicit system requests before the model can act."""
import re

# Only strip recognized conversational fillers, then match the whole command.
VOLUME_INTRO = re.compile(r"^(?:(?:应该没问题|没问题|好的|好吧|好|可以|行)[，,、。\s]+|(?:那就|那么|那)[，,、\s]*)+")
VOLUME_END = re.compile(r"(?:[，,、\s]*(?:嗯+|啊+|呀+|吧|谢谢))+[。！!\s]*$")
VOLUME_PREFIX = r"(?:请|帮我|请帮我)?\s*(?:把)?(?:扬声器|喇叭|播报)?(?:的)?(?:音量|声音)"
ABSOLUTE = re.compile(
    VOLUME_PREFIX + r"(?:调到|调成|调为|调整到|调整为|调回|调回到|设为|设置为|设置到)(?:百分之([零〇一二两三四五六七八九十百]+)|(\d{1,3})\s*%?)[。！!]?")
RELATIVE = re.compile(VOLUME_PREFIX + r"(?:调|放|开)?([大小高低])(?:一点|一些|点)?[。！!]?")
RESTORE_VOLUME = re.compile(VOLUME_PREFIX + r"(?:调回去|恢复到之前|恢复原来的大小)[。！!]?")
QUERY_VOLUME = re.compile(r"(?:请问|告诉我)?(?:现在|当前)?(?:扬声器|喇叭)?(?:的)?音量(?:是)?多少[？?。]?")
CONTINUOUS = re.compile(r"(?:请(?:帮我)?|帮我)?(?:把)?(?:(开启|打开|启动|恢复|关闭|关掉|停止|禁用)连续对话|连续对话(开启|打开|启动|恢复|关闭|关掉|停止|禁用))")
TIME = re.compile(r"几点|当前时间|现在时间|系统时间|本机时间|今天几号|今天是几号|今天.*星期几")
STATUS = (
    ("temperature", re.compile(r"温度|多少度|(?:CPU|处理器|开发板|板子).{0,10}几度", re.I)),
    ("cpu", re.compile(r"CPU.*(?:使用率|占用|负载)|(?:使用率|占用).*CPU", re.I)),
    ("memory", re.compile(r"内存")),
    ("ip", re.compile(r"\bIP\b|IP地址", re.I)),
    ("all", re.compile(r"系统状态|开发板状态|板子状态|系统信息")),
)
CHASSIS = r"(?:机器人(?:底盘)?|小车(?:底盘)?|底盘|车)"
CHASSIS_STOP = re.compile(
    r"(?:请(?:帮我)?|帮我|麻烦你)?(?:让|把)?"
    + rf"(?:{CHASSIS})?(?:现在|马上|立即)?(?:停车|停下(?:来)?|停一下|停止运动)"
)
ROBOT_QUERIES = (
    ("voltage", re.compile(CHASSIS + r"(?:现在|当前|的)*(?:电池)?电压(?:现在|当前|是)*(?:多少(?:伏)?|几伏)")),
    ("enabled", re.compile(
        CHASSIS + r"(?:现在|当前|的)*(?:电机|运动)?(?:(?:是否|有没有|有没)使能|使能(?:了吗|了么|没有|吗))"
    )),
    ("stopped", re.compile(
        rf"(?:{CHASSIS})?(?:现在|当前)?(?:(?:是否|有没有|有没)(?:已(?:经)?)?停稳|(?:已(?:经)?)?停稳(?:了吗|了么|没有|吗))"
    )),
)


def select_robot_tool(text):
    question = re.sub(r"[\s，,。！？!?]", "", text)
    if CHASSIS_STOP.fullmatch(question):
        return "stop_base", {}
    question = re.sub(r"^(?:请问|帮我查一下|帮我看看|告诉我)", "", question)
    for item, pattern in ROBOT_QUERIES:
        if pattern.fullmatch(question):
            return "get_robot_status", {"item": item}
    return None


DIGITS = dict(zip("零一二三四五六七八九",range(10))) | {"〇":0,"两":2}


def number(text):
    if text == "一百":
        return 100
    if "十" in text:
        left, right = text.split("十",1)
        if len(left) <= 1 and len(right) <= 1:
            return (DIGITS.get(left, 1 if not left else -10) * 10
                    + DIGITS.get(right, 0 if not right else -100))
    return DIGITS.get(text, -1)


def select_system_tool(text):
    text = text.strip().replace("％","%")
    if match := CONTINUOUS.fullmatch(text.rstrip("。！？!?")):
        verb = match[1] or match[2]
        return "set_continuous_dialogue", {"enabled": verb in ("开启", "打开", "启动", "恢复")}
    volume_text = VOLUME_END.sub("", VOLUME_INTRO.sub("", text))
    if match := ABSOLUTE.fullmatch(volume_text):
        percent = int(match[2]) if match[2] else number(match[1])
        if 0 <= percent <= 100:
            return "set_speaker_volume", {"mode":"set","percent":percent}
        return None
    if RESTORE_VOLUME.fullmatch(volume_text):
        return "set_speaker_volume", {"mode":"restore"}
    if match := RELATIVE.fullmatch(volume_text):
        return "set_speaker_volume", {"mode":"up" if match[1] in "大高" else "down","percent":10}
    if QUERY_VOLUME.fullmatch(text):
        return "set_speaker_volume", {"mode":"get"}
    if re.search(r"怎么|如何|办法|原理|为什么|不要|别|如果|假设|举例",text):
        return None
    if TIME.search(text):
        return "get_system_time", {}
    items = [name for name, pattern in STATUS if pattern.search(text)]
    if items:
        return "get_system_status", {"item":"all" if len(items)>1 else items[0]}
    return None
