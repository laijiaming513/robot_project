"""Shared credential loading and request signing for XFYun speech services."""

import base64
from email.utils import formatdate
import hmac
import os
from pathlib import Path
import shlex
from urllib.parse import urlencode, urlsplit


CONFIG = Path.home() / ".config" / "k1-voice" / "xfyun.env"
CREDENTIAL_NAMES = ("XFYUN_APP_ID", "XFYUN_API_KEY", "XFYUN_API_SECRET")


def credentials(*names):
    values = {}
    if CONFIG.is_file():
        for line in CONFIG.read_text(encoding="utf-8").splitlines():
            name, separator, value = line.strip().removeprefix("export ").partition("=")
            if separator and name.strip() in names:
                try:
                    fields = shlex.split(value, comments=True)
                except ValueError:
                    raise ValueError(f"讯飞配置格式错误：{name.strip()}") from None
                if len(fields) > 1:
                    raise ValueError(f"讯飞配置格式错误：{name.strip()}")
                values[name.strip()] = fields[0] if fields else ""
    for name in names:
        values[name] = os.environ.get(name, values.get(name, "")).strip()
        if not values[name]:
            raise ValueError(f"缺少 {name}，请检查 {CONFIG}")
    return tuple(values[name] for name in names)


def encode(data):
    return base64.b64encode(data).decode("ascii")


def signed_url(endpoint, key, secret):
    target = urlsplit(endpoint)
    date = formatdate(usegmt=True)
    canonical = f"host: {target.netloc}\ndate: {date}\nGET {target.path} HTTP/1.1"
    signature = encode(hmac.digest(secret.encode(), canonical.encode(), "sha256"))
    authorization = (
        f'api_key="{key}", algorithm="hmac-sha256", '
        f'headers="host date request-line", signature="{signature}"'
    )
    return endpoint + "?" + urlencode({
        "host": target.netloc, "date": date, "authorization": encode(authorization.encode()),
    })
