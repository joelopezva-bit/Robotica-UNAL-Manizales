from setuptools import find_packages, setup

package_name = 'inspection_mission'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='joel',
    maintainer_email='joel@todo.todo',
    description='Coordinacion de mision autonoma con Nav2 e inspeccion visual',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrulla_nav2 = inspection_mission.patrulla_nav2:main',
            'mision_integrada = inspection_mission.mision_integrada:main',
            'demo_en_vivo = inspection_mission.demo_en_vivo:main',
        ],
    },
)
