from setuptools import find_packages, setup

package_name = 'sentry_tuner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='PolarBear E-Control',
    maintainer_email='dev@polarbear.local',
    description='哨兵 PID 辨识 / 自动调参工具',
    license='GPL-3.0-or-later',
    entry_points={
        'console_scripts': [
            'sentry-tune = sentry_tuner.tuner:main',
            'sentry-gimbal-sign-check = sentry_tuner.gimbal_sign_check:main',
            'sentry-gimbal-open-loop = sentry_tuner.gimbal_open_loop_test:main',
        ],
    },
)