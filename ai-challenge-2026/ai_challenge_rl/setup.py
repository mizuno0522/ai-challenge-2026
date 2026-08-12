import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ai_challenge_rl'

setup(
    name=package_name,
    version='0.0.1',
    # テストコード等を除外してパッケージを検索
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament のパッケージインデックスマーカー（これが無いと ros2 run / launch の
        # package='ai_challenge_rl' 解決に失敗する）
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        # package.xml のインストール
        ('share/' + package_name, ['package.xml']),
        
        # ルート直下の launch/ フォルダ内にあるすべての起動スクリプトをインストール
        (os.path.join('share', package_name, 'launch'), 
         glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
         
        # ルート直下の config/ フォルダ内にあるすべてのYAML設定ファイルをインストール
        (os.path.join('share', package_name, 'config'), 
         glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Reinforcement Learning environment for Automotive AI Challenge using AWSIM',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ros2 run ai_challenge_rl rl_training_node で起動するためのエントリポイント
            'rl_training_node = ai_challenge_rl.rl_training_node:main',
        ],
    },
)
