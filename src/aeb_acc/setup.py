from setuptools import setup

package_name = 'aeb_acc'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='khatvangi',
    maintainer_email='khatvangi@todo.todo',
    description='AEB ACC package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'aeb_node            = aeb_acc.aeb_node:main',
            'acc_node            = aeb_acc.acc_node:main',
            'lead_vehicle_script = aeb_acc.lead_vehicle_script:main',
            'gui_node            = aeb_acc.gui_node:main',
        ],
    },
)
