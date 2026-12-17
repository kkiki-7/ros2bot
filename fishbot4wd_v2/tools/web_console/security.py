"""控制台口令生成、持久化与恒定时间校验。"""
import hmac
import os
import secrets
from pathlib import Path

from web_console.config import TOKEN_FILE


def token_ok(provided, expected):
    """恒定时间比较口令；任何一方为空都拒绝。"""
    if not provided or not expected:
        return False
    try:
        return hmac.compare_digest(str(provided).encode("utf-8"), str(expected).encode("utf-8"))
    except Exception:  # noqa: BLE001
        return False


def load_console_token(path=None, env=None):
    """FISHBOT_CONSOLE_TOKEN 优先；否则沿用 ~/.fishbot/console_token 里已有的口令（重启不变，
    用户只需记一次链接）；都没有才随机生成。始终以 0600 写回。要换口令：删掉该文件再重启控制台。"""
    path = Path(path) if path is not None else TOKEN_FILE
    env = os.environ if env is None else env
    token = (env.get("FISHBOT_CONSOLE_TOKEN") or "").strip()
    if not token:
        try:
            old = path.read_text(encoding="utf-8").strip()
        except OSError:
            old = ""
        token = old if len(old) >= 16 and old.isascii() else secrets.token_urlsafe(16)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(token + "\n")
    try:
        os.chmod(str(path), 0o600)  # 文件已存在时 os.open 的 mode 不生效
    except OSError:
        pass
    return token
