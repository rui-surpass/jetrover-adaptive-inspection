"""Validate the factory camera environment without guessing device settings."""
def require_camera_environment(environment):
    missing=[key for key in ('DEPTH_CAMERA_TYPE','need_compile') if not environment.get(key)]
    if missing:
        raise RuntimeError('厂家相机环境未加载：'+', '.join(missing)+'；请使用机器人原有ROS2终端，不手动猜测变量。')
    if environment['need_compile'] not in ('True','False'):
        raise RuntimeError('need_compile应为厂家定义的True或False；当前值：'+repr(environment['need_compile']))
    # The exported wrapper silently selects a different USB camera for other values.
    if environment['DEPTH_CAMERA_TYPE']!='Dabai':
        raise RuntimeError('本项目现场相机应为Dabai；当前DEPTH_CAMERA_TYPE='+repr(environment['DEPTH_CAMERA_TYPE'])+'，拒绝启动另一种相机。')
