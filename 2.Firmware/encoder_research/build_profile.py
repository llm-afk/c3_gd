"""Build in a temporary staging tree, without opening a probe."""
from pathlib import Path
import argparse,sys,tempfile,shutil,subprocess
here=Path(__file__).resolve().parent
parser=argparse.ArgumentParser()
parser.add_argument('profile',choices=['10','20','30','Rev'])
profile=parser.parse_args().profile
folder=here/'build'/profile
with tempfile.TemporaryDirectory() as td:
    target=Path(td)/'2.Firmware/encoder_fixture'
    shutil.copytree(here/'base',target)
    if profile!='20':
        shutil.copytree(here/'profiles'/profile,target,dirs_exist_ok=True)
    image=Path(td)/'3.Software/编码器校准工装'
    image.mkdir(parents=True)
    subprocess.run([sys.executable,'-B',target/'build.py',here.parent],check=True)
    folder.mkdir(parents=True,exist_ok=True)
    for name in ['fixture.bin','image.json']:
        shutil.copyfile(image/name,folder/name)
    print(folder)
