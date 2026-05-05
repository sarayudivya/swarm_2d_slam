from setuptools import setup

package_name = 'swarm_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    # Non-Python install artifacts are handled by CMakeLists.txt (launch,
    # config, package.xml, resource marker). setuptools data_files globs run
    # from the build directory during ament_python_install_package and often
    # install nothing.
    data_files=[],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='divya',
    maintainer_email='divya@swarm.local',
    description='Top-level swarm launch composition.',
    license='Apache-2.0',
)
