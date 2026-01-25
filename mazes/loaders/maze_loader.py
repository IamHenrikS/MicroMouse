"""
Docstring for mazes.loaders.maze_loader

Purpose:
The file is solely used to retrieve data in the terms of 
.txt fills which contains ASCII-descriptions. 
The system overview is as follows:
data (github) --> maze_loader --> data/mazes --> parser. 

Dependencys
- pip install aiohttp
- JSON: manifest (contains the load of the import)
Courtesy of: https://github.com/micromouseonline/mazefiles
"""
import json
import aiohttp
from pathlib import Path
from typing import Dict

BASE_GITHUB = (
    "https://raw.githubusercontent.com/"
    "micromouseonline/mazefiles/master/classic"
)

class MazeLoader:
    """
    Fetch and caches the raw data from github.
    Stores the .txt file containing ASCII in folder:
    data/
      ├── manifest.json
      ├── maze1.txt
      ├── maze2.txt
    # Note:
    _ : indicates its internally used only.
    """

    def __init__(self, data_root: Path | None = None):
        self.data_root = data_root or Path("data")
        self.data_root.mkdir(parents=True, exist_ok=True)

        self.manifest_path = self.data_root / "manifest.json"
        self.manifest: Dict[str,str] = self._load_manifest()

    def _load_manifest(self) -> Dict[str, str]:
        if not self.manifest_path.exists():
            raise FileNotFoundError(
                f"Missing manifest file: {self.manifest_path}"
            )
        return json.loads(self.manifest_path.read_text(encoding="utf-8"))

    async def fetch(self) -> None:
        """
        Retreieve the .txt files availble in the manifest.
        But only if the new files does not exist.
        """
        async with aiohttp.ClientSession() as session:
            for name, filename in self.manifest.items():
                local_path = self.data_root / filename

                if local_path.exists():
                    continue

                url = f"{BASE_GITHUB}/{filename}"
                await self._download(session, url, local_path)
    
    async def _download(
            self,
            session: aiohttp.ClientSession,
            url: str,
            target: Path
    ) -> None:
        
        # Verify that we get response from the url before init of get().
        async with session.get(url) as response:
            if response.status != 200:
                raise RuntimeError(
                    f"Failed to fetch {url} (status {response.status})"
                )
            
            target.write_text(
                await response.text(),
                encoding = "utf-8"
            )
            
    def list_local(self) -> Dict[str, Path]:
        """
        Return available local mazes by display name.
        """
        return {
            name: self.data_root / filename
            for name, filename in self.manifest.items()
            if (self.data_root / filename).exists()
        }





