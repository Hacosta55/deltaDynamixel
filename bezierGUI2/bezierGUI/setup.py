from setuptools import setup
import os
from glob import glob

package_name = 'bezierGUI'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'ui'), glob('virtualJoy/*.ui')),  # UI file installed here
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='carlos_horus',
    maintainer_email='acostacarl55@gmail.com',
    description='GUI robot DELTA',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'GUI = bezierGUI.virtual_joy_module:main',
        ],
    },
)

