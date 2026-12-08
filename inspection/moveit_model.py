"""Match the planning semantics to the factory Tank's fixed chassis assembly."""
import xml.etree.ElementTree as ET


def real_semantics(urdf, srdf):
    robot=ET.fromstring(urdf)
    joint=robot.find("joint[@name='wheel_joint']")
    if joint is None or joint.get('type')!='fixed':
        return srdf
    parent,child=joint.find('parent'),joint.find('child')
    if parent is None or child is None or (parent.get('link'),child.get('link'))!=('base_link','wheel_link'):
        return srdf
    offset=joint.find('origin')
    if offset is not None and any(float(n)!=0. for key in ('xyz','rpy') for n in offset.get(key,'0 0 0').split()):
        return srdf
    for link in ('base_link','wheel_link'):
        mesh=robot.find(f"link[@name='{link}']/collision/geometry/mesh")
        if mesh is None or mesh.get('filename')!=f'package://jetrover_description/meshes/tank/{link}.stl':
            return srdf
    semantics=ET.fromstring(srdf)
    if not any({pair.get('link1'),pair.get('link2')}=={'base_link','wheel_link'}
               for pair in semantics.findall('disable_collisions')):
        ET.SubElement(semantics,'disable_collisions',link1='base_link',link2='wheel_link',reason='Adjacent')
        return ET.tostring(semantics,encoding='unicode')
    return srdf
