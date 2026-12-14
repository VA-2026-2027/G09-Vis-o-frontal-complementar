from setuptools import setup,find_packages
from glob import glob
setup(name="g9_camera",version="1.0.0",packages=find_packages(),
      data_files=[("share/ament_index/resource_index/packages",["resource/g9_camera"]),
                  ("share/g9_camera",["package.xml"]),
                  ("share/g9_camera/launch",glob("launch/*.launch.py"))],
      install_requires=["setuptools"],zip_safe=True,
      maintainer="Grupo 9",maintainer_email="group9@example.invalid",license="MIT",
      description="Camera perception and simulation",
      entry_points={"console_scripts":["perception=g9_camera.perception:main",
                       "behaviour=g9_camera.behaviour:main","simulator=g9_camera.simulator:main",
                       "preflight=g9_camera.preflight:main","export_bag=g9_camera.export_bag:main",
                       "visualiser=g9_camera.visualiser:main","image_folder=g9_camera.image_folder:main"]})
