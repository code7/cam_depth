# -*- coding: utf-8 -*-
"""生成 RSA 密钥对，并把公钥写入 common/public_key.py。

只在厂商电脑上运行一次（或换密钥时运行）。私钥默认写到
``~/.camdepth/keys/license_private.pem``，不要提交进仓库、不要拷到设备。

用法::

    python tools/make_keys.py
    python tools/make_keys.py --key-dir D:\\secure\\camdepth --force
"""

import argparse
import hashlib
import os
import sys
from pathlib import Path

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

try:
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
except ImportError:
    raise SystemExit("需要 cryptography：pip install cryptography")


PUBLIC_KEY_TEMPLATE = '''# -*- coding: utf-8 -*-
"""RSA 公钥（由 tools/make_keys.py 生成，请勿手改）。

生成时间：{created}
指纹：{fingerprint}

这里只放公钥。私钥必须保存在厂商自己的电脑上，绝对不能进仓库、
不能进设备镜像。
"""

# {bits}-bit RSA modulus, hex string
RSA_N_HEX = "{n}"

# public exponent
RSA_E = {e}
'''


def main():
    parser = argparse.ArgumentParser(description="生成授权用 RSA 密钥对")
    parser.add_argument("--key-dir",
                        default=str(Path.home() / ".camdepth" / "keys"),
                        help="私钥保存目录（默认 ~/.camdepth/keys）")
    parser.add_argument("--bits", type=int, default=3072,
                        choices=(2048, 3072, 4096))
    parser.add_argument("--force", action="store_true",
                        help="覆盖已有私钥（会让旧 license 全部失效）")
    parser.add_argument("--public-module",
                        default=os.path.join(ROOT, "common", "public_key.py"))
    args = parser.parse_args()

    key_dir = Path(args.key_dir).expanduser().resolve()
    key_dir.mkdir(parents=True, exist_ok=True)
    private_path = key_dir / "license_private.pem"
    public_path = key_dir / "license_public.pem"

    if private_path.exists() and not args.force:
        raise SystemExit(
            f"私钥已存在：{private_path}\n"
            f"如果确实要换密钥，请加 --force（旧 license 会全部失效）")

    key = rsa.generate_private_key(public_exponent=65537, key_size=args.bits)
    private_pem = key.private_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PrivateFormat.PKCS8,
        encryption_algorithm=serialization.NoEncryption())
    public_pem = key.public_key().public_bytes(
        encoding=serialization.Encoding.PEM,
        format=serialization.PublicFormat.SubjectPublicKeyInfo)

    private_path.write_bytes(private_pem)
    public_path.write_bytes(public_pem)
    try:
        os.chmod(private_path, 0o600)
    except OSError:
        pass

    numbers = key.private_numbers().public_numbers
    der = key.public_key().public_bytes(
        encoding=serialization.Encoding.DER,
        format=serialization.PublicFormat.SubjectPublicKeyInfo)
    fingerprint = hashlib.sha256(der).hexdigest()

    module = PUBLIC_KEY_TEMPLATE.format(
        created=__import__("time").strftime("%Y-%m-%d %H:%M:%S"),
        fingerprint=fingerprint,
        bits=args.bits,
        n=format(numbers.n, "x"),
        e=numbers.e)
    Path(args.public_module).write_text(module, encoding="utf-8")

    print("密钥已生成：")
    print(f"  私钥（离线保存）：{private_path}")
    print(f"  公钥（可公开）：  {public_path}")
    print(f"  已写入：          {args.public_module}")
    print(f"  指纹：            {fingerprint}")
    print()
    print("下一步：重新编译/部署后端，然后运行 tools/make_license.py 签发 license。")


if __name__ == "__main__":
    main()
