from glob import glob

from setuptools import find_packages, setup

package_name = 'lab_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.png')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='rokey@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'send_goal = lab_pkg.send_goal:main',
            'sign_goal_listener = lab_pkg.sign_goal_listener:main',
            'social_costmap = lab_pkg.social_costmap:main',
            'scan_sanitizer = lab_pkg.scan_sanitizer:main',
        ],
    },
)
