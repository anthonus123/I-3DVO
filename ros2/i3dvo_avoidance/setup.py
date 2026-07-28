from setuptools import find_packages, setup

package_name = 'i3dvo_avoidance'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Anthony Maalouly',
    maintainer_email='anthonymaalouly@gmail.com',
    description='I-3DVO offboard reference generator for the aerial-autonomy-stack',
    license='MIT License',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'i3dvo_avoidance = i3dvo_avoidance.node:main',
        ],
    },
)
