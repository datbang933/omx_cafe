from setuptools import setup

package_name = 'omx_collision_guard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='konor123',
    maintainer_email='221259830+konor123@users.noreply.github.com',
    description='Keeps several OMX-F followers that share a workspace from running into each other.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'collision_guard = omx_collision_guard.node:main',
            'start_pose_check = omx_collision_guard.start_check:main',
        ],
    },
)
