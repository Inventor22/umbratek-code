from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
import xacro


SHARE = get_package_share_path('utra_description')
MODELS = Path(__file__).resolve().parents[4] / 'scripts/model'


def robot(**args):
    return ET.fromstring(xacro.process_file(
        str(SHARE / 'urdf/utra6_1000.urdf.xacro'), mappings=args).toxml())


def shapes(link):
    return [(c.get('name'), c.find('origin').attrib, c.find('geometry')[0].tag,
             c.find('geometry')[0].attrib) for c in link.findall('collision')]


def test_installed_model_matches_source():
    model = robot()
    source = ET.parse(MODELS / 'utra6_1000/utra6_1000_robot.urdf')
    for original in source.findall("./joint[@type='revolute']"):
        joint = model.find(f"./joint[@name='{original.get('name')}']")
        for item in ('parent', 'child', 'origin', 'axis'):
            assert joint.find(item).attrib == original.find(item).attrib
    cart = ET.parse(MODELS / 'cart/utra_cart.urdf').find('link')
    assert shapes(model.find("./link[@name='cart']")) == shapes(cart)
    for mesh in model.iter('mesh'):
        prefix = 'package://utra_description/meshes/'
        uri = mesh.get('filename')
        assert uri.startswith(prefix)
        part, name = uri.removeprefix(prefix).split('/')
        assert (SHARE / 'meshes' / part / name).read_bytes() == (MODELS / part / 'meshes' / name).read_bytes()


def test_hardware_selection():
    live = robot(include_cart='false')
    assert live.find("./link[@name='cart']") is None
    assert live.findtext("./ros2_control/hardware/param[@name='read_only']") == 'true'
    assert not live.findall(".//state_interface/param[@name='initial_value']")
    mock = robot(use_mock_hardware='true')
    assert mock.findtext('./ros2_control/hardware/plugin') == 'mock_components/GenericSystem'
    assert not mock.findall('./ros2_control/hardware/param')
    assert len(mock.findall(".//state_interface/param[@name='initial_value']")) == 6
