from glob import glob
from setuptools import find_packages, setup


package_name = 'trace_localization_recovery'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/models/trace_diffbot', glob('models/trace_diffbot/*')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Task Author',
    maintainer_email='task-author@example.invalid',
    description='Independent localization-recovery evaluation environment.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'case_runner = trace_localization_recovery.case_runner:main',
            'odom_tf_broadcaster = trace_localization_recovery.odom_tf_broadcaster:main',
            'recovery_supervisor = trace_localization_recovery.recovery_supervisor:main',
            'safety_cmd_gate = trace_localization_recovery.safety_cmd_gate:main',
            'scan_fault_relay = trace_localization_recovery.scan_fault_relay:main',
        ],
    },
)

