#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32 MX FOC 代码上传到 GitHub
自动创建仓库并上传所有源文件
"""

import urllib.request
import urllib.error
import json
import base64
import os
import sys
import shutil
from pathlib import Path

PROJECT_DIR = Path(__file__).parent
API_BASE = "https://api.github.com"

# 需要上传的文件和目录（不包含 build 等临时文件）
INCLUDE_PATTERNS = [
    ("main", "**/*.cpp"),
    ("main", "**/*.h"),
    ("main", "**/CMakeLists.txt"),
    ("main", "**/*.ino"),
    ("tools", "**/*.py"),
    ("tools", "**/*.bat"),
    ("tools", "**/*.md"),
    ("", "*.txt"),
    ("", "CMakeLists.txt"),
    ("", ".gitignore"),
    ("", "README.md"),
    ("", "sdkconfig"),
    ("", "sdkconfig.defaults"),
    (".vscode", "**/*.json"),
]

EXCLUDE_DIRS = {"build", "build_*", "managed_components", "__pycache__"}


def api_request(url, method="GET", data=None, token=None):
    """发送 GitHub API 请求"""
    headers = {
        "Accept": "application/vnd.github+json",
        "User-Agent": "ESP32-FOC-Uploader",
    }
    if token:
        headers["Authorization"] = f"Bearer {token}"

    req = urllib.request.Request(url, method=method, headers=headers)
    body = None
    if data is not None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        headers["Content-Type"] = "application/json"
        req.data = body
        req.add_header("Content-Type", "application/json")

    try:
        with urllib.request.urlopen(req, timeout=60) as resp:
            if resp.status == 204:
                return True, None
            content = resp.read().decode("utf-8")
            if content:
                return True, json.loads(content)
            return True, None
    except urllib.error.HTTPError as e:
        error_detail = e.read().decode("utf-8", errors="replace")
        try:
            err_json = json.loads(error_detail)
            error_msg = err_json.get("message", error_detail)
        except Exception:
            error_msg = error_detail
        print(f"  [错误 {e.code}] {error_msg}")
        return False, error_msg
    except Exception as e:
        print(f"  [网络错误] {e}")
        return False, str(e)


def collect_files():
    """收集需要上传的文件"""
    files = []
    print(f"项目目录: {PROJECT_DIR}")

    for root, dirs, filenames in os.walk(PROJECT_DIR):
        # 跳过排除目录
        dirs[:] = [
            d for d in dirs
            if d not in EXCLUDE_DIRS
            and not d.startswith("build")
        ]

        for filename in filenames:
            filepath = Path(root) / filename
            rel_path = filepath.relative_to(PROJECT_DIR)

            # 检查扩展名和规则
            parts = rel_path.parts

            # 跳过临时文件/编译输出
            if filepath.suffix in (".log", ".old", ".pyc", ".pyo"):
                continue
            if str(rel_path).startswith("build"):
                continue
            if "__pycache__" in parts:
                continue

            # 只上传有意义的文件
            valid = False
            # 源代码
            if filepath.suffix in (
                ".cpp", ".c", ".h", ".hpp", ".ino", ".py",
                ".txt", ".md", ".json", ".bat", ".sh",
                ".cmake", ".yml", ".yaml", ".ini", ".cfg",
            ):
                valid = True
            # 特定文件
            if filename in (
                "CMakeLists.txt", "sdkconfig", "sdkconfig.defaults",
                ".gitignore", "README.md", "Makefile",
            ):
                valid = True
            # 隐藏文件（.开头的特殊配置）
            if filename in (".clangd",):
                valid = True

            if valid:
                files.append((str(rel_path), filepath))

    # 按路径排序
    files.sort(key=lambda x: x[0])
    return files


def create_repo(token, username, repo_name, description=""):
    """创建 GitHub 仓库"""
    print(f"\n正在创建仓库 {username}/{repo_name}...")
    url = f"{API_BASE}/user/repos"
    data = {
        "name": repo_name,
        "description": description,
        "private": False,
        "has_issues": True,
        "has_wiki": True,
        "auto_init": False,
    }
    ok, result = api_request(url, "POST", data, token)
    if ok:
        print(f"  ✅ 仓库创建成功: https://github.com/{username}/{repo_name}")
        return True
    # 可能仓库已存在
    if result and "already exists" in str(result).lower():
        print(f"  ⚠️ 仓库已存在，继续上传文件")
        return True
    return False


def upload_file(token, username, repo_name, rel_path, filepath):
    """上传单个文件"""
    url = f"{API_BASE}/repos/{username}/{repo_name}/contents/{rel_path}"
    try:
        content = filepath.read_bytes()
    except Exception as e:
        print(f"  ❌ 无法读取: {rel_path} ({e})")
        return False

    encoded = base64.b64encode(content).decode("ascii")
    data = {
        "message": f"Add {rel_path}",
        "content": encoded,
        "branch": "main",
    }

    ok, result = api_request(url, "PUT", data, token)
    if ok:
        print(f"  ✅ {rel_path}")
        return True
    else:
        # 检查是否文件已存在（用 PUT 更新）
        # 先获取 SHA
        ok2, info = api_request(url, "GET", None, token)
        if ok2 and isinstance(info, dict) and "sha" in info:
            data["sha"] = info["sha"]
            data["message"] = f"Update {rel_path}"
            ok3, _ = api_request(url, "PUT", data, token)
            if ok3:
                print(f"  ✅ 更新: {rel_path}")
                return True
        print(f"  ❌ 失败: {rel_path}")
        return False


def main():
    print("=" * 60)
    print("  ESP32 MX FOC - GitHub 上传工具")
    print("=" * 60)

    # 收集凭证
    print("\n[步骤 1/3] 获取 GitHub 凭证")
    print("  请到 https://github.com/settings/tokens 创建一个 Token")
    print("  (勾选 repo 权限)")
    print()

    token = input("请输入 GitHub Personal Access Token: ").strip()
    if not token:
        print("❌ Token 不能为空")
        sys.exit(1)

    username = input("请输入 GitHub 用户名: ").strip()
    if not username:
        print("❌ 用户名不能为空")
        sys.exit(1)

    repo_name = input("请输入仓库名 (默认: ESP32_MX_FOC): ").strip()
    if not repo_name:
        repo_name = "ESP32_MX_FOC"

    description = input("请输入仓库描述 (默认: ESP32 无刷电机 FOC 矢量控制): ").strip()
    if not description:
        description = "ESP32 无刷电机 FOC (Field Oriented Control) 矢量控制固件"

    # 验证 token
    print(f"\n[步骤 2/3] 验证 GitHub 凭证...")
    ok, user_info = api_request(f"{API_BASE}/user", "GET", None, token)
    if not ok:
        print("❌ Token 无效或无网络连接，请检查后重试")
        sys.exit(1)
    print(f"  ✅ 已登录: {user_info.get('login', username)}")

    # 创建仓库
    if not create_repo(token, username, repo_name, description):
        print("❌ 仓库创建失败")
        sys.exit(1)

    # 收集文件
    print(f"\n[步骤 3/3] 收集并上传文件...")
    files = collect_files()
    print(f"  共找到 {len(files)} 个文件")
    print()

    success = 0
    failed = 0

    for rel_path, filepath in files:
        if upload_file(token, username, repo_name, rel_path, filepath):
            success += 1
        else:
            failed += 1

    print("\n" + "=" * 60)
    print(f"上传完成: 成功 {success} 个, 失败 {failed} 个")
    print(f"仓库地址: https://github.com/{username}/{repo_name}")
    print("=" * 60)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n用户取消")
    except Exception as e:
        print(f"\n❌ 运行错误: {e}")
        import traceback
        traceback.print_exc()
