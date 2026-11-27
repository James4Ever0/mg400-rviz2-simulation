"""Setup package."""

from glob import glob

from setuptools import setup

package_name = 'mg400_bringup'

setup(
    name=package_name,
    version='1.4.1',
    packages=[
        package_name,
    ],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='m12watanabe1a',
    maintainer_email='m12watanabe1a@gmail.com',
    description='Dobot MG400 launch file associated packages.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mg400_telemetry = mg400_bringup.telemetry_gui:main',
            'mg400_camera_view = mg400_bringup.camera_view:main',
            'mg400_xyzr_gui = mg400_bringup.xyzr_gui:main',
            'mg400_button_status = mg400_bringup.button_status_gui:main',
            'mg400_button_target = mg400_bringup.button_target_gui:main',
            'mg400_rviz_view = mg400_bringup.rviz_view:main',
        ],
    },
)
