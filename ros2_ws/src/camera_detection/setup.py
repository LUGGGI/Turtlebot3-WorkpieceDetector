from setuptools import find_packages, setup

package_name = 'camera_detection'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/model_v4n_ncnn_model', [
          'model_v4n_ncnn_model/metadata.yaml', 
          'model_v4n_ncnn_model/model_ncnn.py', 
          'model_v4n_ncnn_model/model.ncnn.bin', 
          'model_v4n_ncnn_model/model.ncnn.param']),
        ('share/' + package_name, ['image2.png'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros',
    maintainer_email='beck-lukas@gmx.net',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_detection = camera_detection.camera_detection:main'
        ],
    },
)
