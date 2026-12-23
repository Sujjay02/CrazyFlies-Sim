"""Run-folder handling shared by fly_lawnmower_hw.py and fly_step_response.py."""
import glob
import os


def set_aside_logs(run_dir):
    """Move an aborted flight's drone<i>.csv into run_dir/failed/, as run_sweep.sh does,
    so the scoring scripts skip the run but the data is kept. Returns that folder."""
    failed = os.path.join(run_dir, "failed")
    os.makedirs(failed, exist_ok=True)
    for path in glob.glob(os.path.join(run_dir, "drone*.csv")):
        os.replace(path, os.path.join(failed, os.path.basename(path)))
    return failed
