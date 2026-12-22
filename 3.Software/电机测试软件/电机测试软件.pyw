import ctypes
import traceback

if __name__ == "__main__":
    try:
        from app.ui.window import main
        main()
    except Exception:
        ctypes.windll.user32.MessageBoxW(None, traceback.format_exc(), "电机测试软件 · 启动失败", 16)
