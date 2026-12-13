"""Environment-scoped, atomic map checkpoints. A map NPZ is self-contained."""
import hashlib,json,os,re,time,uuid
from pathlib import Path
import numpy as np

def sync_directory(path):
    fd=os.open(path,os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)

def atomic_bytes(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name('.'+path.name+'.'+uuid.uuid4().hex)
    try:
        with tmp.open('wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        os.replace(tmp,path)
        sync_directory(path.parent)
    finally:
        if tmp.exists():tmp.unlink()

def environment_directory(root,name,world):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}',name):raise ValueError('Invalid environment_id')
    directory=Path(root).expanduser()/name;world_hash=hashlib.sha256(Path(world).read_bytes()).hexdigest()
    metadata=directory/'environment.json'
    if metadata.exists():
        info=json.loads(metadata.read_text())
        if info.get('world_sha256')!=world_hash:raise ValueError('Environment world changed; use a new environment_id')
    else:
        atomic_bytes(metadata,json.dumps({'schema':1,'environment_id':name,'world_sha256':world_hash}).encode())
    return directory

def current_map(directory):
    directory=Path(directory);pointer=directory/'current.json'
    if not pointer.exists():return None
    info=json.loads(pointer.read_text());path=(directory/info['file']).resolve()
    if not path.is_relative_to(directory.resolve()):raise ValueError('Map checkpoint escapes environment directory')
    with path.open('rb') as f:
        if hashlib.file_digest(f,'sha256').hexdigest()!=info['sha256']:raise ValueError('Saved map checksum mismatch')
    with np.load(path,allow_pickle=False) as saved:
        if not {'points','grid','resolution','origin','ground_z'}<=set(saved.files):raise ValueError('Incomplete map checkpoint')
        if saved['points'].ndim!=2 or saved['points'].shape[1]!=3 or not len(saved['points']):raise ValueError('Invalid saved point cloud')
    return str(path)

def checkpoint(directory,**arrays):
    directory=Path(directory);snap=directory/'checkpoints'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]+'.npz')
    snap.parent.mkdir(parents=True,exist_ok=True)
    with snap.open('wb') as f:np.savez_compressed(f,**arrays);f.flush();os.fsync(f.fileno())
    sync_directory(snap.parent)
    with snap.open('rb') as f:digest=hashlib.file_digest(f,'sha256').hexdigest()
    atomic_bytes(directory/'current.json',json.dumps({'schema':1,'file':str(snap.relative_to(directory)),'sha256':digest,'saved_at':time.time()}).encode())
    # Compatibility export for tools/evidence; launcher loads the immutable checkpoint.
    atomic_bytes(directory/'map_3d.npz',snap.read_bytes())
    return str(snap)


def checkpoint_identity(path, directory, environment, require_context=False):
    """Return permanent map UUID; reject cross-site checkpoints and path escapes."""
    directory=Path(directory).resolve()
    path=Path(path).resolve()
    if not path.is_relative_to(directory):
        raise ValueError("Map checkpoint is outside the verified site directory")
    metadata=directory/"environment.json"
    site_hash=json.loads(metadata.read_text())["world_sha256"] if metadata.is_file() else ""
    with np.load(path,allow_pickle=False) as saved:
        context={"environment_id","site_identity_sha256","map_id"}
        if context <= set(saved.files):
            if str(saved["environment_id"].item())!=environment or str(saved["site_identity_sha256"].item())!=site_hash:
                raise ValueError("Map checkpoint belongs to a different site identity")
            return str(uuid.UUID(str(saved["map_id"].item())))
        if require_context:
            raise ValueError("Legacy checkpoint lacks site-bound map identity; remap or migrate under supervision")
    with path.open("rb") as stream:
        return str(uuid.uuid5(uuid.NAMESPACE_OID,hashlib.file_digest(stream,"sha256").hexdigest()))
