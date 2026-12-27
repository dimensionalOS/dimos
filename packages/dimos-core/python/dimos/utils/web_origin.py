# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Which web pages may use a server that a run opens on this computer."""

from functools import lru_cache
from ipaddress import IPv4Address, IPv6Address, ip_address
from urllib.parse import urlsplit

from dimos.core.global_config import global_config
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Only a local network hands out these names. The owner of any other name can point it at
# this computer, and then their page has the same host as our server.
_LOCAL_SUFFIXES = (".local", ".lan", ".internal", ".home.arpa", ".ts.net")


def page_allowed(origin: str | None, host: str | None) -> bool:
    """Whether to answer a request with these `Origin` and `Host` headers.

    A browser names the page in `Origin` on every websocket and every POST, and the page cannot
    change that. Programs send no `Origin` and always get in. Neither does a page's plain GET
    (an image, a frame, a link), so a server that relies on this check must not act on a GET.

    A page gets in when it comes from this computer, when `allowed_pages` lists it, or when it
    comes from the host it connects to, on any port, under an IP address or a local name.
    """
    if origin is None:
        return True
    page = _host(origin)
    if isinstance(page, str):
        this_computer = page == "localhost" or page.endswith(".localhost")
        local_name = "." not in page or page.endswith(_LOCAL_SUFFIXES)
    else:
        this_computer = page.is_loopback
        local_name = True
    same_host = local_name and page == _host(f"//{host or ''}")
    listed = origin in (item.strip() for item in global_config.allowed_pages.split(","))
    # `null` has no host. Any website can send it, so not even the list lets it in.
    if page and (this_computer or same_host or listed):
        return True
    _log_refused(origin, host)
    return False


def _host(url: str) -> str | IPv4Address | IPv6Address:
    """The host of a URL. An address is parsed, because IPv6 can spell the same one in many ways."""
    try:
        name = urlsplit(url).hostname or ""
    except ValueError:  # an IPv6 address that is none
        return ""
    try:
        return ip_address(name)
    except ValueError:
        return name


@lru_cache(maxsize=128)  # Once per page and server: a refused page keeps trying.
def _log_refused(origin: str, host: str | None) -> None:
    logger.warning(
        "Refused a web page that is not from this computer. If you trust it, open it from "
        "localhost or start with `dimos --allowed-pages <page>`",
        page=origin,
        server=host,
    )
