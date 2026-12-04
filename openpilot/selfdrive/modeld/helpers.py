import sys
from pathlib import Path

from openpilot.system.hardware import AGNOS

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path() -> Path:
  # comma master names the big (chestnut) model big_driving_tinygrad.pkl; NAP nap-alpha ships the 3X small model only
  return MODELS_DIR / 'driving_tinygrad.pkl'

def load_oob(path):
  from tinygrad import Context
  device = 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)
