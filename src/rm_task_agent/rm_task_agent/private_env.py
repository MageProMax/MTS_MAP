"""Read the agent's private dotenv file without exposing its contents in errors."""
import os
import re
import stat


_LINE = re.compile(r'''(?:export[ \t]+)?DEEPSEEK_API_KEY[ \t]*=[ \t]*(?:"([^"]*)"|'([^']*)'|([^ \t#]*))[ \t]*(?:#.*)?$''')
_MAX_BYTES = 8192


def load_private_env(path):
    """Return only the key for the task-agent child; missing/empty file is okay."""
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK)
    except FileNotFoundError:
        return {}
    except OSError:
        raise ValueError('private env file cannot be opened safely') from None
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise ValueError('private env file must be owned by the current user and accessible only to them')
        if info.st_size > _MAX_BYTES:
            raise ValueError('private env file is too large')
        raw = os.read(fd, _MAX_BYTES + 1)
    finally:
        os.close(fd)
    if len(raw) > _MAX_BYTES:
        raise ValueError('private env file is too large')
    try:
        content = raw.decode('utf-8')
    except UnicodeDecodeError:
        raise ValueError('private env file must be UTF-8') from None
    key = None
    for line in content.splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        match = _LINE.fullmatch(line)
        if not match or key is not None:
            raise ValueError('private env file must contain one DEEPSEEK_API_KEY assignment')
        key = next((item for item in match.groups() if item is not None), '')
        if key and any(not 33 <= ord(char) <= 126 for char in key):
            raise ValueError('private env key contains invalid characters')
    return {'DEEPSEEK_API_KEY': key} if key else {}
