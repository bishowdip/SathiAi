from glob import glob

from setuptools import find_packages, setup

package_name = 'companion_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/meshes', glob('meshes/*')),
        ('share/' + package_name + '/models', glob('models/*')),
        ('share/' + package_name + '/web', glob('web/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bishowdip',
    maintainer_email='187919603+bishowdip@users.noreply.github.com',
    description='Companion robot that follows its registered owner',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'decision_node = companion_robot.decision_node:main',
            'find_legs = companion_robot.find_legs:main',
            'find_owner = companion_robot.find_owner:main',
            'follow_node = companion_robot.follow_node:main',
            'gestures = companion_robot.gestures:main',
            'journey_log = companion_robot.journey_log:main',
            'photo_node = companion_robot.photo_node:main',
            'predict_owner = companion_robot.predict_owner:main',
            'pretend_camera = companion_robot.pretend_camera:main',
            'safety_node = companion_robot.safety_node:main',
            'trials = companion_robot.trials:main',
            'virtual_esp32 = companion_robot.virtual_esp32:main',
            'walker = companion_robot.walker:main',
            'web_page = companion_robot.web_page:main',
        ],
    },
)
