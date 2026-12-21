"""Explicit long-term memories and small, local prompt retrieval."""

import re
import unicodedata


MAX_MEMORY_CHARS = 200
MAX_PROMPT_MEMORIES = 3
COMMAND = re.compile(r"""^(?:请\s*)?(记住|忘掉)[\s：:，,、]*(.*?)\s*[。！？!?；;]*$""")


def normalize(text):
    return "".join(char for char in unicodedata.normalize("NFKC", text).casefold()
                   if char.isalnum())


def topic_of(text):
    # A named fact can be updated without repeating its old value.
    match = re.match(r"^(.{1,24}?)[：:＝=]|^(.{1,24}?(?:名字|名称|昵称|偏好|生日|地址|电话))\s*(?:是|叫|为)", text)
    return normalize(next(group for group in match.groups() if group)) if match else ""


def init_memory(db):
    db.execute("""
        CREATE TABLE IF NOT EXISTS memories (
            memory_key TEXT PRIMARY KEY,
            normalized TEXT NOT NULL,
            content TEXT NOT NULL,
            updated_at TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP
        )
    """)


def apply_command(db, transcript):
    """Return a spoken confirmation and whether a memory was removed."""
    match = COMMAND.fullmatch(transcript.strip())
    if not match:
        return None
    action, text = match.groups()
    text = text.strip(" \t“”\"")
    normalized = normalize(text)
    if not normalized:
        return ("请说清楚你要记住或忘掉的内容。", False)
    if action == "记住":
        if len(text) > MAX_MEMORY_CHARS:
            return (f"请把要记住的内容缩短到{MAX_MEMORY_CHARS}个字以内。", False)
        key = topic_of(text) or normalized
        with db:
            db.execute("""
                INSERT INTO memories(memory_key, normalized, content) VALUES (?, ?, ?)
                ON CONFLICT(memory_key) DO UPDATE SET
                    normalized=excluded.normalized, content=excluded.content,
                    updated_at=CURRENT_TIMESTAMP
            """, (key, normalized, text))
        return ("好，我记住了。", False)

    exact = db.execute(
        "SELECT memory_key FROM memories WHERE memory_key=? OR normalized=?",
        (normalized, normalized),
    ).fetchall()
    matches = exact
    if not matches and len(normalized) >= 2:
        matches = db.execute(
            "SELECT memory_key FROM memories WHERE instr(normalized, ?) > 0 LIMIT 2",
            (normalized,),
        ).fetchall()
    if len(matches) > 1:
        return ("找到多条相关记忆，请说完整一点。", False)
    if not matches:
        return ("没有找到这条长期记忆。", False)
    with db:
        result = db.execute("DELETE FROM memories WHERE memory_key=?", matches[0])
    if result.rowcount:
        return ("好，我已经忘掉这条记忆了。", True)
    return ("没有找到这条长期记忆。", False)


def related_memories(db, question):
    query = normalize(question)
    pairs = {query[i:i + 2] for i in range(len(query) - 1)}
    # Ignore generic question wording and prefer longer matches.
    pairs -= {"什么", "请问", "你知", "知道", "记得", "一下"}
    ranked = []
    for key, content, normalized in db.execute("""
        SELECT memory_key, content, normalized FROM memories ORDER BY updated_at DESC, rowid DESC
    """):
        score = sum(pair in normalized for pair in pairs)
        if len(key) >= 2 and key in query:
            score += len(key)
        if score:
            ranked.append((score, content))
    ranked.sort(key=lambda item: item[0], reverse=True)
    return [content for _, content in ranked[:MAX_PROMPT_MEMORIES]]
