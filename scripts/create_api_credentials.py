#!/usr/bin/env python3
"""Create independent random secrets and a digest-only server config; never overwrite."""
import argparse
import hashlib
import json
import os
import secrets
from pathlib import Path

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("directory",type=Path)
    args=parser.parse_args()
    args.directory.mkdir(mode=0o700,parents=True,exist_ok=True)
    config={"lease_seconds":3.0,"principals":{}}
    paths=[args.directory/name for name in ("operator.token","observer.token","security.json")]
    if any(p.exists() for p in paths):
        raise SystemExit("Existing credentials; use a new directory")
    for principal,role in (("operator","operator"),("observer","viewer")):
        token=secrets.token_urlsafe(48)
        config["principals"][principal]={"role":role,"token_sha256":hashlib.sha256(token.encode()).hexdigest()}
        with os.fdopen(os.open(args.directory/(principal+".token"),os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600),"w") as f:
            f.write(token+"\n")
    with os.fdopen(os.open(args.directory/"security.json",os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600),"w") as f:
        json.dump(config,f,indent=2)
    print("Created private token files and digest-only security.json. Never commit or share tokens.")

if __name__=="__main__":
    main()
