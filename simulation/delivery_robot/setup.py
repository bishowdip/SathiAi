from glob import glob

from setuptools import setup

name = 'delivery_robot'
programs = ['safety_node', 'drive_node', 'place_node', 'people_node', 'delivery_node', 'web_node',
            'virtual_esp32', 'street_life', 'survey', 'trials']

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml'])]
    + [(f'share/{name}/{folder}', glob(folder + '/*'))
       for folder in ('config', 'launch', 'urdf', 'worlds', 'models', 'maps', 'web')],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Group 8',
    maintainer_email='group8@example.com',
    description='A small delivery robot',
    license='Apache-2.0',
    entry_points={'console_scripts': [f'{p} = {name}.{p}:main' for p in programs]},
)
