from setuptools import find_packages, setup

package_name = 'pose_control_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kahlil_pollack-hinds',
    maintainer_email='kahlil_pollack-hinds@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pose_publisher = pose_control_pkg.pose_publisher:main',
            'pose_executor = pose_control_pkg.pose_executor:main'
        ],
    },
)
