# G1 静态准入复现

在含 G0 存档的 G1 工作树根目录执行。Git LFS 工作树应含真实轨迹数据，静态脚本会校验这些输入。使用预登记解释器 Python 3.9.18 与 MuJoCo 3.3.2。输出进入临时目录，结束时自动清理。

```powershell
$env:G1_BASELINE = '6415dec0a948e9f5c1e6f6b9deccba31cad16add'
$env:PYTHONDONTWRITEBYTECODE = '1'
$g1Python = 'C:\Users\admin\.conda\envs\rltoorch\python.exe'
@'
import importlib.util
import shutil
import tempfile
from pathlib import Path

script = Path("tools/g1_static_entry_check.py").resolve()
spec = importlib.util.spec_from_file_location("g1_static_entry_check", script)
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)
archive = audit.OUT
with tempfile.TemporaryDirectory(prefix="g1-static-reproduction-") as scratch:
    audit.OUT = Path(scratch)
    for name in ("EXPERIMENT_PLAN.md", "G1_EXECUTION_BRIEF.md"):
        shutil.copyfile(archive / name, audit.OUT / name)
    audit.main()
    timing_files = {"registration.json", "entry_audit_receipt.json"}
    verified = [
        path.name for path in audit.OUT.glob("*.json")
        if path.name not in timing_files
    ]
    assert len(verified) == 10
    for name in verified:
        assert audit.read(audit.OUT / name) == audit.read(archive / name), name
    print(f"Matched {len(verified)} archived JSON files.")
'@ | & $g1Python -
if ($LASTEXITCODE -ne 0) { throw 'G1 static reproduction failed.' }
```

成功复现应报告平移残差约 0.070893815 mm、旋转残差约 0.001648454°，并匹配十份原始 JSON。求解器积分步、锁紧激活和闭环尝试均为 0。
