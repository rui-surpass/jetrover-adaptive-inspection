"""Associate a camera frame with earlier measured feedback, without extrapolation."""
import math


MAX_FEEDBACK_AGE_S = .5
MAX_STATIONARY_DRIFT_RAD = math.radians(1.5)


def select_frame_feedback(history, image_stamp):
    preceding = [sample for sample in history if sample['stamp'] <= image_stamp]
    if len(preceding) < 2:
        return None, '等待至少两组图像时刻之前的实测关节反馈'
    previous, current = preceding[-2:]
    values = current['positions']
    if values.keys() != previous['positions'].keys():
        return None, '实测反馈的关节列表不一致'
    if not 0 <= image_stamp-current['stamp'] <= MAX_FEEDBACK_AGE_S:
        return None, '图像与最近实测关节相差超过 0.5 秒'
    drift = max(abs(value-previous['positions'][name]) for name,value in values.items())
    if drift >= MAX_STATIONARY_DRIFT_RAD:
        return None, '实测关节仍在变化，请等机械臂停稳'
    return (current,drift), None


def require_frame_feedback(metadata, expected_joints):
    feedback = metadata.get('measured_joint_state')
    positions = feedback.get('positions') if isinstance(feedback,dict) else None
    if (not isinstance(positions,dict) or set(positions)!=set(expected_joints)
            or not all(type(x) in (float,int) and math.isfinite(x) for x in positions.values())):
        reason=metadata.get('joint_feedback_issue') or '缺少完整的同帧实测关节位置'
        raise ValueError(f'{reason}。停稳后等新画面，再重新冻结和框选。')
    image_stamp=metadata.get('rgb_stamp')
    joint_stamp=feedback.get('stamp')
    tf_stamp=metadata.get('tf_requested_stamp')
    if (not all(type(stamp) in (float,int) and math.isfinite(stamp) for stamp in (image_stamp,joint_stamp,tf_stamp))
            or abs(tf_stamp-image_stamp)>1e-6 or not 0<=image_stamp-joint_stamp<=MAX_FEEDBACK_AGE_S):
        raise ValueError('图像、TF 与实测关节时间不匹配。停稳后等新画面，再重新冻结和框选。')
    return positions
