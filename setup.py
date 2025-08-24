from setuptools import find_packages, setup

package_name = 'my_franka_scripts'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lyt',
    maintainer_email='lyt@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'draw_square = my_franka_scripts.draw_square:main',
            'draw_square_cartesian = my_franka_scripts.draw_square_cartesian:main', # <-- 新增这一行
            'move_to_point_node = my_franka_scripts.move_to_point_node:main',  # <-- 新增这一行
            'move_to_point_fixed = my_franka_scripts.move_to_point_fixed:main',  # <-- 修复版本
            'simple_move_to_point_node = my_franka_scripts.simple_move_to_point_node:main',  # <-- 简化版本
            'pick_and_place_node = my_franka_scripts.pick_and_place_node:main',  # <-- 抓取释放序列
        ],
    },
)
