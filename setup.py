from setuptools import setup

package_name = 'aruco_box_graph'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/node.yaml', 'config/boxes.yaml']),
        ('share/' + package_name + '/launch', ['launch/aruco_box_graph.launch.py']),
        ('share/' + package_name + '/rviz', ['rviz/aruco_graph.rviz']),
        ('share/' + package_name, ['README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Detect ArUco boxes and publish a graph for RViz (ERC-friendly).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_box_graph_node = aruco_box_graph.aruco_graph_node:main',
            'webcam_pub = aruco_box_graph.webcam_pub:main',    # <-- add this
        ],
    },

)