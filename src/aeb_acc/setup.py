from setuptools import setup

package_name = 'aeb_acc'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khatvangi',
    maintainer_email='avineeshkosuru0@gmail.com',
    description='AEB ACC LKA ADAS package — ROS2 Jazzy',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'aeb_node            = aeb_acc.aeb_node:main',
            'acc_node            = aeb_acc.acc_node:main',
            'lka_node            = aeb_acc.lka_node:main',
            'lead_vehicle_script = aeb_acc.lead_vehicle_script:main',
            'gui_node            = aeb_acc.gui_node:main',
            'dashboard_node      = aeb_acc.dashboard_node:main',
        ],
    },
)
