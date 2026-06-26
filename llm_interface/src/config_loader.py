#!/usr/bin/env python3
import os
import json
try:
    import rospy
except Exception:
    rospy = None

script_dir = os.path.dirname(__file__)

def _get_mode_param():
    # Prefer explicit '/config_mode' param, fallback to  '/markerVisualizationNode/mode' for backwards compatibility
    mode = 'original'
    try:
        # First, prefer the generic launch param `/mode` set by launch files (e.g. <param name="mode" value="..." />)
        if rospy is not None and rospy.has_param('/mode'):
            mode = rospy.get_param('/mode')
        # Also allow checking the relative name 'mode' (in case node namespace is used)
        elif rospy is not None and rospy.has_param('mode'):
            mode = rospy.get_param('mode')
        # Backwards compatibility: older code used '/config_mode'
        elif rospy is not None and rospy.has_param('/config_mode'):
            mode = rospy.get_param('/config_mode')
        # Fallback to markerVisualizationNode's mode param if present
        elif rospy is not None and rospy.has_param('/markerVisualizationNode/mode'):
            mode = rospy.get_param('/markerVisualizationNode/mode')
    except Exception:
        # If rospy isn't initialized or param server unreachable, default to original
        mode = 'original'
    # normalize
    if isinstance(mode, str):
        mode = mode.strip()
    else:
        mode = str(mode)
    return mode

def get_paths():
    """Return tuple (config_path, prompt_path, building_plan_path, mode_label)

    Paths are absolute paths to files inside `../config/` relative to this module.
    """
    mode = _get_mode_param()

    if mode == '' or mode == 'original' or mode.lower() == 'original':
        file_config = 'info.json'
        file_prompt = 'prompts.yaml'
        file_building_plan = 'building_plan.png'
        mode_label = 'original'
    else:
        # allow modes like 'j1', 'j2', 'j3' or 'infoj1' etc.
        if mode.lower().startswith('j'):
            suffix = mode
        elif mode.lower().startswith('infoj'):
            suffix = mode[4:]
        else:
            suffix = mode
        file_config = f'info{suffix}.json'
        file_prompt = f'prompts{suffix}.yaml'
        file_building_plan = f'building_plan{suffix}.png'
        mode_label = suffix

    config_path = os.path.normpath(os.path.join(script_dir, '..', 'config', file_config))
    prompt_path = os.path.normpath(os.path.join(script_dir, '..', 'config', file_prompt))
    building_plan_path = os.path.normpath(os.path.join(script_dir, '..', 'config', file_building_plan))

    return config_path, prompt_path, building_plan_path, mode_label

def load_config():
    config_path, prompt_path, building_plan_path, mode_label = get_paths()
    try:
        with open(config_path, 'r') as f:
            info = json.load(f)
    except Exception:
        # fallback to default info.json in same folder
        fallback = os.path.normpath(os.path.join(script_dir, '..', 'config', 'info.json'))
        with open(fallback, 'r') as f:
            info = json.load(f)
        config_path = fallback
        mode_label = 'original'

    return {
        'config_path': config_path,
        'prompt_path': prompt_path,
        'building_plan_path': building_plan_path,
        'mode': mode_label,
        'info': info
    }

def get_config_path():
    return get_paths()[0]