import time
from server import SESSION,query
for _ in range(900):
    if not SESSION.exists(): break
    try:
        query('stop')
        break
    except (OSError,ValueError):
        time.sleep(.1)
