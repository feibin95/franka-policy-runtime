from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_policy_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models/axis-act', glob('models/axis-act/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='feibin95',
    maintainer_email='37114058+feibin95@users.noreply.github.com',
    description='ROS 2 policy, execution guard, and simulated robot demo',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'integrated_robot = robot_policy_demo.integrated_robot:main',
            'direct_robot = robot_policy_demo.direct_robot:main',
            'direct_scheduler = robot_policy_demo.direct_scheduler:main',
            'sim_robot = robot_policy_demo.sim_robot:main',
            'policy_runtime = robot_policy_demo.policy_runtime:main',
            'policy_adapter = robot_policy_demo.policy_runtime:legacy_main',
            'action_scheduler = robot_policy_demo.action_scheduler:main',
            'execution_guard = robot_policy_demo.execution_guard:main',
        ],
    },
)
