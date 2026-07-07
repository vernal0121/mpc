from glob import glob
from setuptools import find_packages,setup
P="pi12_biped_control"
setup(name=P,version="1.0.0",packages=find_packages(exclude=("test",)),zip_safe=True,
 data_files=[("share/ament_index/resource_index/packages",["resource/"+P]),("share/"+P,["package.xml"]),("share/"+P+"/config",glob("config/*.yaml")),("share/"+P+"/launch",glob("launch/*.launch.py")),("share/"+P+"/scripts",glob("scripts/*.py"))],
 install_requires=["setuptools","numpy<2","scipy","osqp>=1,<2","pin<3","trimesh"],
 extras_require={"test":["pytest>=7.4,<8"]},
 entry_points={"console_scripts":["controller=pi12_biped_control.controller_node:main","csv_logger=pi12_biped_control.csv_logger_node:main"]})
