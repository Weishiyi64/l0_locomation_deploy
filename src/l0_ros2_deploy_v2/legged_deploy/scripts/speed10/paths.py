import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'data/upright_ocp_v1'
SOLVER = os.environ.get('L0_OCP_PYTHON', '/tmp/l0-stop-build/ocp-python')
