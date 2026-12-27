"""FirstAutoTestV8 的兼容启动入口。"""

import sys
from pathlib import Path

if __package__:
    from .FirstAutoTestV8.main import main
else:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from agv_base_driver.FirstAutoTestV8.main import main


if __name__ == "__main__":
    main()
