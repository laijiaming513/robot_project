"""Default model name and streaming sentence boundaries."""

import re

DEFAULT_MODEL = "k1-qwen25-05b-local:latest"
SENTENCE_END = re.compile(r'[。！？!?]+[”」』）"]*|\.+(?=\s)|\n+')
