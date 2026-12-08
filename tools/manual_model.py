"""Fetch existing runtime URDF only. No servo reads and no new driver."""
import argparse,json,shutil,xml.etree.ElementTree as ET
from pathlib import Path

def resolve_mesh(share, package, relative):
    """Accept installed files and the matching vendor colcon build/source link."""
    share=Path(share).resolve()
    rel=Path(relative)
    if rel.is_absolute() or '..' in rel.parts or not rel.parts:
        raise ValueError('无效的模型网格路径：'+relative)
    installed=share/rel
    source=installed.resolve()
    allowed=source.is_relative_to(share)
    if not allowed and package=='jetrover_description' and rel.parts[0]=='meshes':
        # The factory image uses an isolated install with mesh symlinks.
        if len(share.parents)>=4 and tuple(share.parts[-4:])==('install',package,'share',package):
            workspace=share.parents[3]
            allowed=source in (workspace/'build'/package/rel,
                               workspace/'src'/'simulations'/package/rel)
    if not allowed or not source.is_file():
        raise ValueError(f'模型网格缺失或路径超出厂家工作区：package://{package}/{relative}（实际路径：{source}）')
    return source

def main():
    p=argparse.ArgumentParser();p.add_argument('--out',required=True,type=Path);a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    node=None;initialized=False
    try:
        import rclpy
        from rcl_interfaces.srv import GetParameters
        rclpy.init();initialized=True;node=rclpy.create_node('inspection_manual_model')
        client=node.create_client(GetParameters,'/robot_state_publisher/get_parameters')
        if not client.wait_for_service(timeout_sec=5):raise ValueError('机器人模型服务未就绪')
        req=GetParameters.Request();req.names=['robot_description'];future=client.call_async(req)
        rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        if not future.done() or future.result() is None:raise ValueError('模型读取超时')
        values=future.result().values
        if len(values)!=1 or values[0].type!=4:raise ValueError('模型参数类型错误')
        xml=values[0].string_value
        if 'mock_components' in xml:raise ValueError('拒绝把mock模型作为实体模型')
        target=a.out/'runtime.urdf';target.write_text(xml,encoding='utf-8')
        from ament_index_python.packages import get_package_share_directory
        meshes={};total=0
        for mesh in ET.fromstring(xml).iter('mesh'):
            uri=mesh.get('filename','')
            if uri in meshes:continue
            if not uri.startswith('package://'):raise ValueError('外观模型仅接受厂家ROS包内资源：'+uri)
            package,rel=uri[10:].split('/',1)
            source=resolve_mesh(get_package_share_directory(package),package,rel)
            total+=source.stat().st_size
            if total>100_000_000:raise ValueError('模型外观资源超出100MB限制')
            dest=a.out/'meshes'/('%03d'%len(meshes)+source.suffix);dest.parent.mkdir(exist_ok=True)
            shutil.copyfile(source,dest);meshes[uri]=str(dest.relative_to(a.out).as_posix())
        (a.out/'mesh_manifest.json').write_text(json.dumps(meshes),encoding='utf-8')
        result={'status':'manual_model_ready','model_file':str(target),'mesh_count':len(meshes)};code=0
    except Exception as e:result={'status':'failed','error':str(e)};code=2
    finally:
        if node:node.destroy_node()
        if initialized:rclpy.shutdown()
    (a.out/'result.json').write_text(json.dumps(result,ensure_ascii=False),encoding='utf-8');return code
if __name__=='__main__':raise SystemExit(main())
