from setuptools import setup, find_packages
package_name = 'simtofly_control_gui'
setup(name=package_name, version='6.0.0', packages=find_packages(exclude=('test',)),
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True, maintainer='SIMTOFLY',
      maintainer_email='user@example.com', description='Modular SIMTOFLY integrated control station',
      license='Apache-2.0', entry_points={'console_scripts': ['control_gui = simtofly_control_gui.control_gui:main']})
