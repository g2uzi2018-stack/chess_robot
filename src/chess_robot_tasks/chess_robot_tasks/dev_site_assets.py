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


def speed_profile_params(yaml_texts_in_load_order, scan_profile):
    """按 ROS 参数文件优先级合并，生成设备速度/加速度上限的五档参数。"""
    def flatten(mapping, prefix=''):
        result = {}
        for key, value in mapping.items():
            name = prefix + key
            if isinstance(value, dict):
                result.update(flatten(value, name+'.'))
            else:
                result[name] = value
        return result

    wildcard, node = {}, {}
    for content in yaml_texts_in_load_order:
        for key, section in yaml.safe_load(content).items():
            if key in ('/**', 'chess_robot_arm', '/chess_robot_arm'):
                (wildcard if key == '/**' else node).update(flatten(section['ros__parameters']))
    params = dict(wildcard, **node)
    vmax = min(params['limits.velocity_rad_s'])
    amax = min(params['limits.acceleration_rad_s2'])
    names = [f'speed_{n}' for n in range(1, 6)]
    generated = {'profiles.names': params.get('profiles.names', ['low', 'high', 'conservative']) + names}
    for n, name in enumerate(names, 1):
        generated[f'profiles.{name}.speed_rad_s'] = float(n/5*vmax)
        generated[f'profiles.{name}.acceleration_rad_s2'] = float(n/5*amax)
    if 'exploration.stages' in params:
        generated['exploration.stages'] = params['exploration.stages'] + names
        prefix = f'exploration.{scan_profile}.'
        for key, value in params.items():
            if key.startswith(prefix):
                for name in names:
                    generated[f'exploration.{name}.'+key[len(prefix):]] = value
    nested = {}
    for key, value in generated.items():
        cursor = nested
        parts = key.split('.')
        for part in parts[:-1]:
            cursor = cursor.setdefault(part, {})
        cursor[parts[-1]] = value
    return {'chess_robot_arm': {'ros__parameters': nested}}
