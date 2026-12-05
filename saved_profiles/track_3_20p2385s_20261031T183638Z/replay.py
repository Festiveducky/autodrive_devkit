from pathlib import Path
import sys
root = Path(__file__).resolve().parent
sys.path.insert(0, str(root/"runtime"))
from autodrive_roboracer.preset_replay import main
main(root=root)
