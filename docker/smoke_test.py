"""Checks that the vehicle image and the built workspace work (`auv test`)."""
import importlib
import os
import subprocess
import sys

IMPORTS = ['numpy', 'scipy', 'cv2', 'torch', 'torchvision', 'tensorrt', 'ultralytics', 'lap',
           'pymavlink.mavutil', 'brping', 'serial', 'rclpy', 'cv_bridge', 'py_trees', 'py_trees_ros',
           'marine_acoustic_msgs.msg']
ROS_PACKAGES = ['robot_localization', 'gscam2', 'waterlinked_dvl_driver', 'bno055', 'xacro',
                'robot_state_publisher', 'image_transport_plugins']
WORKSPACE = ['auv_interfaces', 'auv_bringup', 'auv_bt', 'auv_control', 'auv_hardware',
             'auv_planning', 'auv_vision', 'auv_description', 'auv_cam']
GST_ELEMENTS = ['nvv4l2decoder', 'nvvidconv', 'h264parse', 'v4l2src']
failed = []


def check(name, func):
    try:
        detail = func()
        print(f'  ok    {name}' + (f'  ({detail})' if detail else ''))
    except Exception as e:  # report every problem, not only the first
        failed.append(name)
        print(f'  FAIL  {name}: {type(e).__name__}: {e}')


def import_module(name):
    return getattr(importlib.import_module(name), '__version__', '')


def gpu():
    import torch
    if not torch.cuda.is_available():
        raise RuntimeError('CUDA is not available')
    x = torch.rand(256, 256, device='cuda')
    float((x @ x).sum())
    return f'{torch.cuda.get_device_name(0)}, CUDA {torch.version.cuda}'


def opencv_cuda():
    import cv2
    if cv2.cuda.getCudaEnabledDeviceCount() < 1:
        raise RuntimeError('OpenCV was built without CUDA')


def cv_bridge_roundtrip():
    import numpy as np
    from cv_bridge import CvBridge
    image = np.zeros((4, 6, 3), np.uint8)
    bridge = CvBridge()
    assert bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(image, 'bgr8'), 'bgr8').shape == image.shape


def ros_package(name):
    from ament_index_python.packages import get_package_prefix
    return get_package_prefix(name)


def shared_libraries(package, executable):
    path = os.path.join(ros_package(package), 'lib', package, executable)
    out = subprocess.run(['ldd', path], capture_output=True, text=True, check=True).stdout
    missing = [line.split()[0] for line in out.splitlines() if 'not found' in line]
    if missing:
        raise RuntimeError(f'missing libraries: {missing}')


def gst_element(name):
    subprocess.run(['gst-inspect-1.0', name], capture_output=True, check=True)


def main():
    print('GPU')
    check('torch', gpu)
    check('opencv', opencv_cuda)
    print('Python')
    for name in IMPORTS:
        check(name, lambda n=name: import_module(n))
    check('cv_bridge round trip', cv_bridge_roundtrip)
    print('ROS packages')
    for name in ROS_PACKAGES + WORKSPACE:
        check(name, lambda n=name: ros_package(n))
    check('ekf_node libraries', lambda: shared_libraries('robot_localization', 'ekf_node'))
    check('gscam_main libraries', lambda: shared_libraries('gscam2', 'gscam_main'))
    print('GStreamer')
    for name in GST_ELEMENTS:
        check(name, lambda n=name: gst_element(n))
    print(f'\n{len(failed)} problem(s): {", ".join(failed)}' if failed else '\nEverything works.')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
