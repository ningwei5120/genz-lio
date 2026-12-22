#!/usr/bin/env python3
"""在线传感器（Livox）网络前置检查与配置诊断（纯函数，不依赖 ROS）。

- host_ip_owned(ip)      ：UDP bind 探测该 IP 是否属于本机网卡（不发包、无需 root）。
- require_host_ip_owned  ：启动前校验；不属于本机时抛出可操作错误。
- probe_sensor_ip(config)：解析配置 → 定位网卡 → 查 ARP 邻居 → 返回诊断报告。

dry-run 保持纯静态（不调用 require_host_ip_owned），只有真正启动会话/驱动时才校验。
"""
from __future__ import annotations

import ipaddress
import json
import socket
import struct
from pathlib import Path


class HostIpError(ValueError):
    """host IP 不属于本机（bind 会失败）。"""


def host_ip_owned(ip: str) -> bool:
    """该 IPv4 是否绑定在本机任一网卡上（UDP 绑定探测，无需发包/root）。"""
    try:
        ipaddress.IPv4Address(str(ip))
    except ipaddress.AddressValueError:
        return False
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.bind((str(ip), 0))
        return True
    except OSError:
        return False
    finally:
        probe.close()


def require_host_ip_owned(ip: str, config_path: str | None = None) -> None:
    """不属于本机时给出可操作错误（含添加地址的命令）。"""
    if host_ip_owned(ip):
        return
    where = f'（{config_path}）' if config_path else ''
    raise HostIpError(
        f'Livox 配置的 host IP {ip} 不属于本机任何网卡{where}，驱动会 bind failed。\n'
        f'可操作修复：\n'
        f'  1) 把配置 host_net_info.cmd_data_ip / point_data_ip 改成当前网卡 IP，或\n'
        f'  2) 把该 IP 加到网卡：sudo ip addr add {ip}/24 dev <网卡名>，或\n'
        f'  3) 使用与现场网络匹配的实机配置（控制台「检测传感器 IP」可给出本机网卡与候选）。')


def read_sensor_config(path: str | Path) -> dict:
    """解析 Livox JSON：返回 host_ip / lidar_ips / raw。结构不完整时抛 ValueError。"""
    document = json.loads(Path(path).read_text(encoding='utf-8'))
    section = document.get('MID360')
    if not isinstance(section, dict):
        raise ValueError('配置缺少 MID360 段')
    host = section.get('host_net_info') or {}
    if isinstance(host, list):
        host = host[0] if host and isinstance(host[0], dict) else {}
    host_ip = host.get('cmd_data_ip') or host.get('point_data_ip') or host.get('host_ip')
    lidar_ips: list[str] = []
    for entry in section.get('lidar_configs') or []:
        if isinstance(entry, dict) and entry.get('ip'):
            lidar_ips.append(str(entry['ip']))
    return {'host_ip': str(host_ip) if host_ip else '', 'lidar_ips': lidar_ips,
            'path': str(path)}


def local_ipv4_addresses() -> list[str]:
    """本机 IPv4 地址（/proc/net/fib_trie 不可移植时回退到 UDP 绑定探测）。"""
    addresses: list[str] = []
    try:
        import fcntl
        import array
        max_addresses = 128
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, 0)
        buf = array.array('B', b'\0' * (max_addresses * 16))
        try:
            out = fcntl.ioctl(sock.fileno(), 0x8912,  # SIOCGIFCONF
                              struct.pack('iL', len(buf), buf.buffer_info()[0]))
            count = struct.unpack('iL', out)[0]
            for index in range(count // 16):
                address = socket.inet_ntoa(buf[index * 16 + 4:index * 16 + 8])
                addresses.append(address)
        finally:
            sock.close()
    except Exception:  # noqa: BLE001 - 探测失败不影响主流程
        pass
    try:
        out = __import__('subprocess').run(['ip', '-4', '-o', 'addr', 'show'],
                                           capture_output=True, text=True, timeout=5)
        for line in out.stdout.splitlines():
            parts = line.split()
            for part in parts:
                if '/' in part and part.count('.') == 3:
                    address = part.split('/')[0]
                    if address not in addresses:
                        addresses.append(address)
    except Exception:  # noqa: BLE001
        pass
    return addresses


def probe_sensor_ip(config_path: str | Path) -> dict:
    """传感器网络自诊断：host IP 归属 → 网卡 → 雷达 ARP 邻居 → 可操作线索。"""
    report: dict = {'path': str(config_path), 'ok': False, 'problems': [], 'clues': []}
    try:
        config = read_sensor_config(config_path)
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        report['problems'].append(f'配置解析失败：{exc}')
        return report
    host_ip = config['host_ip']
    report['host_ip'] = host_ip
    report['lidar_ips'] = config['lidar_ips']
    if not host_ip:
        report['problems'].append('配置缺少 host_net_info.cmd_data_ip')
    elif not host_ip_owned(host_ip):
        report['problems'].append(
            f'host IP {host_ip} 不属于本机网卡；本机地址：{local_ipv4_addresses() or "未知"}')
        report['clues'].append(f'sudo ip addr add {host_ip}/24 dev <网卡>  或改用实机配置')
    else:
        report['host_ip_owned'] = True
    for lidar_ip in config['lidar_ips']:
        try:
            ipaddress.IPv4Address(lidar_ip)
        except ipaddress.AddressValueError:
            report['problems'].append(f'雷达 IP {lidar_ip} 不是合法 IPv4')
    neighbors = arp_neighbors()
    report['neighbors'] = neighbors
    for lidar_ip in config['lidar_ips']:
        if lidar_ip in neighbors:
            report['clues'].append(f'雷达 {lidar_ip} 已在 ARP 表中（{neighbors[lidar_ip]}）')
        else:
            report['clues'].append(f'雷达 {lidar_ip} 未出现在 ARP 表（检查网线/电源/同网段）')
    report['ok'] = not report['problems']
    return report


def arp_neighbors() -> dict[str, str]:
    """读取内核 IPv4 ARP 表（ip neigh），返回 {ip: lladdr}。"""
    table: dict[str, str] = {}
    try:
        out = __import__('subprocess').run(['ip', 'neigh', 'show'], capture_output=True,
                                           text=True, timeout=5)
        for line in out.stdout.splitlines():
            parts = line.split()
            if not parts or 'lladdr' not in parts:
                continue
            lladdr = parts[parts.index('lladdr') + 1] if parts.index('lladdr') + 1 < len(parts) else ''
            table[parts[0]] = lladdr
    except Exception:  # noqa: BLE001
        pass
    return table


def format_probe_report(report: dict) -> str:
    lines = [f'传感器配置：{report.get("path")}']
    lines.append(f'  host IP：{report.get("host_ip") or "（缺失）"}'
                 f'{"（本机拥有）" if report.get("host_ip_owned") else ""}')
    if report.get('lidar_ips'):
        lines.append(f'  雷达 IP：{", ".join(report["lidar_ips"])}')
    for problem in report.get('problems', []):
        lines.append(f'  问题：{problem}')
    for clue in report.get('clues', []):
        lines.append(f'  线索：{clue}')
    lines.append('  结论：网络配置可达' if report.get('ok') else '  结论：发现问题（见上）')
    return '\n'.join(lines)
