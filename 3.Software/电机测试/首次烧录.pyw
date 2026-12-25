"""Standalone Boot + App programming entry. Never auto-connect CAN."""
if __name__ == "__main__":
    import runpy
    import sys
    from pathlib import Path
    sys.argv.append("--flash")
    runpy.run_path(str(Path(__file__).with_name("电机测试.pyw")), run_name="__main__")
