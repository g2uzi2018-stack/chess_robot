"""加载开发现场推理入口的模型路径和环境。"""
import os

import yaml


def inference_environment(root):
    site = yaml.safe_load((root / "config/pick/dev_site.yaml").read_text())
    inference = site["inference"]
    env = {key: str(value) for key, value in inference["settings"].items()}
    for variable, model in inference["artifacts"].items():
        path = root / model["path"]
        if not path.is_file():
            raise FileNotFoundError(f"{variable}: {path}")
        env[variable] = str(path)
    for variable, paths in inference["library_paths"].items():
        entries = []
        for name in paths:
            path = root / name
            if not path.is_dir():
                raise FileNotFoundError(f"{variable}: {path}")
            entries.append(str(path))
        if os.environ.get(variable):
            entries.append(os.environ[variable])
        env[variable] = os.pathsep.join(entries)
    return env
