"""Launch the primary Streamlit dashboard."""
from pathlib import Path
import subprocess,sys
def main():
    app=Path.home()/"SIMTOFLY/integration/simtofly_dashboard/app.py"
    if not app.is_file(): raise SystemExit(f"Dashboard not found: {app}")
    try: import streamlit
    except ImportError: raise SystemExit("Install dependencies: python3 -m pip install --user -r ~/SIMTOFLY/integration/simtofly_dashboard/requirements.txt")
    raise SystemExit(subprocess.call([sys.executable,"-m","streamlit","run",str(app)]))
