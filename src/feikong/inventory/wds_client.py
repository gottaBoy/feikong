"""WDS (Warehouse Dispatch System) API client.

Syncs coil identification results back to the existing WDS platform.
Reuses the same API endpoints as the job-config frontend.
"""

from __future__ import annotations

import logging
from typing import Any, Optional

import aiohttp

logger = logging.getLogger(__name__)

DEFAULT_BASE_URL = "https://wds-eapi-dev.zerontruck.com"


class WdsClient:
    """Async HTTP client for WDS API."""

    def __init__(self, base_url: str = DEFAULT_BASE_URL) -> None:
        self._base_url = base_url.rstrip("/")
        self._session: Optional[aiohttp.ClientSession] = None

    async def _ensure_session(self) -> aiohttp.ClientSession:
        if self._session is None or self._session.closed:
            self._session = aiohttp.ClientSession()
        return self._session

    async def get_vehicles(self) -> list[dict[str, Any]]:
        session = await self._ensure_session()
        url = f"{self._base_url}/api/metrics/vehicles"
        async with session.post(url, json={}) as resp:
            resp.raise_for_status()
            data = await resp.json()
            return data.get("result", [])

    async def get_loading_points(self) -> list[dict[str, Any]]:
        session = await self._ensure_session()
        url = f"{self._base_url}/loading-points/by-type"
        async with session.get(url) as resp:
            resp.raise_for_status()
            data = await resp.json()
            return data.get("result", [])

    async def report_coil_identification(
        self,
        coil_id: str,
        yard_location: str,
        confidence: float,
        drone_id: int,
    ) -> bool:
        """Report a coil identification result to WDS.

        This endpoint may not exist yet — placeholder for future WDS integration.
        """
        session = await self._ensure_session()
        url = f"{self._base_url}/api/inventory/coil-identification"
        payload = {
            "coilId": coil_id,
            "yardLocation": yard_location,
            "confidence": confidence,
            "droneId": drone_id,
            "source": "feikong_sim",
        }
        try:
            async with session.post(url, json=payload) as resp:
                if resp.status == 200:
                    return True
                logger.warning("WDS report failed: %d %s", resp.status, await resp.text())
                return False
        except Exception as e:
            logger.warning("WDS report error: %s", e)
            return False

    async def close(self) -> None:
        if self._session and not self._session.closed:
            await self._session.close()
