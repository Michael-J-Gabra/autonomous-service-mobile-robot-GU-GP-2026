from setuptools import setup

package_name = 'hoverboard_driver'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='Robo',
    maintainer_email='robo@robo-desktop',
    description='Hoverboard differential-drive ROS 2 driver.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'hoverboard_node = hoverboard_driver.hoverboard_node:main',
        ],
    },
)
