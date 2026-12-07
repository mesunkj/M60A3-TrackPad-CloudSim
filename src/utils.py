"""Shared utilities for Colab/local path management, config loading, plotting, and reporting."""

from __future__ import annotations

import json
import os
import platform
import shutil
import subprocess
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def is_colab() -> bool:
    """Detect whether execution is inside Google Colab."""
    try:
        import google.colab  # type: ignore  # noqa: F401
        return True
    except ImportError:
        return False


def _is_dir_writable(target_dir: Path) -> bool:
    """Return True if target_dir can be created and written to (handles read-only shared Drive folders)."""
    try:
        target_dir.mkdir(parents=True, exist_ok=True)
        probe = target_dir / ".colab_write_probe"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink()
        return True
    except OSError:
        return False


def setup_workspace(
    project_root: Optional[str] = None,
    use_google_drive: bool = True,
    drive_folder_name: str = "M60A3-TrackPad-CloudSim",
    output_dir_override: Optional[str] = None,
) -> Dict[str, Path]:
    """Mount Google Drive on Colab (if requested) and return standardized project paths.

    Supports both direct Google Drive folders AND shared-folder shortcuts
    (`/content/drive/.shortcut-targets-by-id/...`):
      - Resolves symlinks cleanly via `os.path.realpath`.
      - Prefers `<project_root>/outputs` when writable (owner or shared Editor account).
      - Automatically falls back to `/content/drive/MyDrive/<drive_folder_name>_outputs`
        if the shared folder is read-only (Viewer account), preventing PermissionError.

    Returns a dict with keys:
      - project_root: directory containing config/, data/, src/
      - output_dir: persistent directory for all 5-stage outputs
      - cad_dir: output_dir / 01_simplified_cad
      - config_path: project_root / config / rig_params.json
      - data_dir: project_root / data
    """
    if is_colab() and use_google_drive:
        from google.colab import drive  # type: ignore

        mount_point = Path("/content/drive")
        if not (mount_point / "MyDrive").exists():
            drive.mount(str(mount_point), force_remount=False)

    if project_root is not None:
        raw_root = Path(project_root).expanduser()
        root = Path(os.path.realpath(str(raw_root)))
    else:
        # Auto-detect relative to this file (src/utils.py -> project root)
        root = Path(os.path.realpath(str(Path(__file__).resolve().parent.parent)))

    if output_dir_override is not None:
        output_dir = Path(os.path.realpath(str(Path(output_dir_override).expanduser())))
        output_dir.mkdir(parents=True, exist_ok=True)
    else:
        preferred_out = root / "outputs"
        if _is_dir_writable(preferred_out):
            output_dir = preferred_out
        elif is_colab() and use_google_drive:
            fallback_out = Path("/content/drive/MyDrive") / f"{drive_folder_name}_outputs"
            fallback_out.mkdir(parents=True, exist_ok=True)
            print(
                f"[INFO] 共享專案目錄目前為唯讀權限（{preferred_out}），"
                f"已自動將本帳號輸出目錄切換至個人雲端硬碟：{fallback_out}"
            )
            output_dir = fallback_out
        else:
            output_dir = Path("/content") / f"{drive_folder_name}_outputs"
            output_dir.mkdir(parents=True, exist_ok=True)

    cad_dir = output_dir / "01_simplified_cad"
    output_dir.mkdir(parents=True, exist_ok=True)
    cad_dir.mkdir(parents=True, exist_ok=True)

    return {
        "project_root": root,
        "output_dir": output_dir,
        "cad_dir": cad_dir,
        "config_path": root / "config" / "rig_params.json",
        "data_dir": root / "data",
    }


def load_config(config_path: Path | str) -> Dict[str, Any]:
    """Load the unified JSON configuration file."""
    with open(config_path, "r", encoding="utf-8") as f:
        return json.load(f)


def save_json(data: Dict[str, Any], path: Path | str) -> Path:
    """Save dictionary as formatted UTF-8 JSON."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    return p


def configure_matplotlib_fonts() -> str:
    """Configure Matplotlib with clean CJK-capable or fallback sans-serif fonts.

    Prevents garbled Chinese characters ('□□□') in Colab Linux environments.
    Returns the chosen primary font family name.
    """
    import matplotlib
    import matplotlib.font_manager as fm

    preferred = [
        "Noto Sans CJK TC",
        "Noto Sans CJK SC",
        "Noto Sans CJK JP",
        "WenQuanYi Zen Hei",
        "WenQuanYi Micro Hei",
        "Microsoft JhengHei",
        "SimHei",
        "DejaVu Sans",
    ]
    available = {f.name for f in fm.fontManager.ttflist}
    chosen = "DejaVu Sans"
    for name in preferred:
        if name in available:
            chosen = name
            break

    matplotlib.rcParams["font.sans-serif"] = [chosen, "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    matplotlib.rcParams["figure.dpi"] = 130
    matplotlib.rcParams["savefig.dpi"] = 180
    return chosen


def verify_stage_prerequisites(
    output_dir: Path, required_files: List[str]
) -> Tuple[bool, List[str]]:
    """Verify that prerequisite output files from earlier stages exist and are non-empty."""
    missing: List[str] = []
    for rel in required_files:
        p = output_dir / rel
        if not p.exists():
            missing.append(f"MISSING: {p}")
        elif p.is_file() and p.stat().st_size == 0:
            missing.append(f"EMPTY: {p}")
    return (len(missing) == 0, missing)


def print_environment_summary() -> Dict[str, str]:
    """Collect and print runtime hardware/software diagnostics (Colab-friendly)."""
    info: Dict[str, str] = {
        "os": f"{platform.system()} {platform.release()}",
        "python": platform.python_version(),
        "cpu_count": str(os.cpu_count() or "unknown"),
        "is_colab": str(is_colab()),
    }
    try:
        with open("/proc/meminfo", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    kb = int(line.split()[1])
                    info["ram_gb"] = f"{kb / (1024 * 1024):.2f} GB"
                    break
    except OSError:
        info["ram_gb"] = "N/A (non-Linux)"

    for tool in ["ccx", "gmsh", "ffmpeg"]:
        info[f"bin_{tool}"] = shutil.which(tool) or "NOT INSTALLED"

    print("=" * 68)
    print(" M60A3-TrackPad-CloudSim | Runtime Environment Diagnostics")
    print("=" * 68)
    for k, v in info.items():
        print(f"  {k:<16s}: {v}")
    print("=" * 68)
    return info


def run_shell(cmd: List[str], cwd: Optional[Path] = None, timeout: int = 600) -> subprocess.CompletedProcess:
    """Execute a subprocess and capture stdout/stderr cleanly."""
    return subprocess.run(
        cmd,
        cwd=str(cwd) if cwd else None,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=timeout,
        check=False,
    )
