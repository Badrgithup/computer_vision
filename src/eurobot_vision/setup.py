from setuptools import setup

package_name = 'eurobot_vision'

setup(
    name=package_name,
    version='0.1.0',
    description='Eurobot vision package (camera, decision/router, aruco & object pipelines)',
    author='Badreddine Younsi',
    author_email='badreddine.younsi@example.com',
    packages=[package_name],
    install_requires=[
        'setuptools',
        'numpy',
        'opencv-python',
        'pyyaml'
    ],
    zip_safe=True,
    maintainer='Badreddine Younsi',
    maintainer_email='badreddine.younsi@example.com',
    classifiers=[
        'Programming Language :: Python :: 3',
    ],
    entry_points={
        'console_scripts': [
            'camera_node = eurobot_vision.camera_node:main',
            'decision_node = eurobot_vision.decision_node:main',
        ],
    },
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml'])
    ],
)
