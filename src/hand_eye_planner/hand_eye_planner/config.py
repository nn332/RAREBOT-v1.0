"""YAML 配置加载，全模块通过 cfg.XXX 访问。"""
import os
import yaml
import numpy as np

_state = {}


def load(conf_dir: str):
    path = os.path.join(conf_dir, 'all.yaml')
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    _state.clear()
    _state.update(data)
    _state['K'] = np.array(_state['K'], dtype=np.float64).reshape(3, 3)
    _state['DIST'] = np.array(_state['DIST'], dtype=np.float64)
    _state['TOOL_T'] = np.array(_state['TOOL_T'], dtype=np.float64)
    _state['JOINT_ALL'] = list(_state['joint_names']) + ['j6']
    _state['offline_model_file'] = os.path.expanduser(_state['offline_model_file'])
    _state['imu_cal_file'] = os.path.expanduser(_state['imu_cal_file'])
    _state['save_dir'] = os.path.expanduser(_state['save_dir'])


def __getattr__(name):
    if name in _state:
        return _state[name]
    raise AttributeError(f'config has no attribute {name!r}')
