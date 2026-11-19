#!/bin/bash
set -e
ssh -p 29318 root@connect.bjb3.seetacloud.com "cd ~/autodl-tmp/pack && ls -lh && sha256sum -c SHA256SUMS"
rsync -ahP --stats -e 'ssh -p 29318' root@connect.bjb3.seetacloud.com:~/autodl-tmp/pack/ ./cloud_backup/
cd cloud_backup && sha256sum -c SHA256SUMS && echo "下载并校验完成，共 4.3 GB"
