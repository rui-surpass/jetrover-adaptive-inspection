"""Translate backend faults without guessing at missing hardware data."""
import json

class StartCollision(ValueError):
    """The measured start state failed the scene validity check."""


def planning_failure(error, folder, motion_requested):
    try:
        progress=json.loads((folder/'progress.json').read_text(encoding='utf-8'))
        stage=progress.get('stage') or '读取规划任务'
    except (OSError,ValueError):
        stage='读取规划任务'
    code='planning_check_failed'
    message=str(error).strip()
    if isinstance(error,StartCollision):
        code='start_collision'
    elif isinstance(error,KeyError) and error.args==('positions',):
        code='frame_joint_feedback_missing'
        message='冻结图缺少对应的实测关节位置。停稳后继续实时画面，等关节反馈和坐标就绪，再冻结和框选。'
    elif isinstance(error,(KeyError,IndexError,TypeError,AttributeError)):
        code='planning_data_format_error'
        message='这一步收到的数据格式异常。请保存本轮结果包供检查。'
    elif isinstance(error,TimeoutError):
        code='planning_timeout'
        message=('等待硬件或规划接口超时。'+message).strip()
    elif not message:
        message='后台任务已中断。请查看任务日志。'
    return {'status':'failed','stage':stage,'error_code':code,'error':message,
            'technical_error':repr(error),'motion_requested':motion_requested,
            'motion_state':'requires_measured_stop_check' if motion_requested else 'not_requested'}


def failure_text(result, folder):
    stage=result.get('stage')
    if not stage:
        try:
            stage=json.loads((folder/'progress.json').read_text(encoding='utf-8')).get('stage')
        except (OSError,ValueError):
            pass
    message=result.get('error') or result.get('message') or '后台未完成，请查看任务日志。'
    if message.strip() in ("'positions'",'positions'):
        message='冻结图缺少对应的实测关节位置。停稳后等待新画面，再冻结和框选。'
    detail=f'{stage}未通过\n{message}' if stage else message
    if result.get('motion_requested') is True:
        detail+='\n本次已尝试发送运动命令。请确认实体是否停稳。'
    elif result.get('motion_requested') is False:
        detail+='\n本次未发送运动命令。'
    return detail
