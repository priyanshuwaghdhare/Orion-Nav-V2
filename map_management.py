import json
import math
import os
import zipfile

from pathlib import Path

from mapping import OccupancyGrid
from navigation_plan import validate_plan

from config import (
    MAP_UNKNOWN,
    MAP_FREE,
    MAP_OCCUPIED,
)


class MapManager:
    """
    Manages Orion-Nav occupancy-map lifecycle and persistence.

    OccupancyGrid remains the authoritative map data structure.

    Responsibilities:
        - prepare a map for a new mapping session
        - track the current map file
        - track unsaved changes
        - save maps
        - save maps to a new file
        - open maps
        - delete map files
        - validate map files

    This module contains no PySide6/UI code.
    """

    FILE_EXTENSION = ".orionmap"

    FORMAT_NAME = "orionmap"
    FORMAT_VERSION = 1

    METADATA_FILENAME = "metadata.json"
    OCCUPANCY_FILENAME = "occupancy.bin"

    # --------------------------------------------------------
    # File encoding
    #
    # OccupancyGrid:
    #
    # UNKNOWN   = -1
    # FREE      = 0
    # OCCUPIED  = 100
    #
    # Binary representation:
    #
    # UNKNOWN   -> 255
    # FREE      -> 0
    # OCCUPIED  -> 100
    # --------------------------------------------------------

    UNKNOWN_BYTE = 255
    FREE_BYTE = 0
    OCCUPIED_BYTE = 100

    def __init__(
        self,
        occupancy_grid=None,
    ):

        if occupancy_grid is None:
            occupancy_grid = OccupancyGrid()

        if not isinstance(
            occupancy_grid,
            OccupancyGrid,
        ):
            raise TypeError(
                "occupancy_grid must be an OccupancyGrid instance."
            )

        # ----------------------------------------------------
        # IMPORTANT:
        #
        # This is the same OccupancyGrid used by the rest
        # of Orion-Nav.
        #
        # MapManager does NOT create a second map.
        # ----------------------------------------------------

        self.occupancy_grid = occupancy_grid

        # ----------------------------------------------------
        # Current map file
        # ----------------------------------------------------

        self.current_map_path = None
        self.home_waypoint = None
        self.navigation_plan = None

        # ----------------------------------------------------
        # Dirty state
        #
        # True = in-memory map has changes that have not
        # been saved.
        # ----------------------------------------------------

        self.dirty = False

        # ----------------------------------------------------
        # Mapping session state
        # ----------------------------------------------------

        self.mapping_active = False

    # ========================================================
    # PROPERTIES
    # ========================================================

    @property
    def current_map_name(self):
        """
        Return the current map filename without extension.

        Returns:
            str or None
        """

        if self.current_map_path is None:
            return None

        return Path(
            self.current_map_path
        ).stem

    @property
    def has_map_file(self):
        """
        True when a map file is currently associated
        with the occupancy grid.
        """

        return self.current_map_path is not None

    @property
    def has_unsaved_changes(self):
        """
        True when the current occupancy grid contains
        changes that have not been saved.
        """

        return self.dirty

    # ========================================================
    # NEW MAPPING
    # ========================================================

    def start_new_mapping(self):
        """
        Prepare the occupancy grid for a new mapping session.

        The existing occupancy grid is cleared.

        Any previous file association is removed because
        this is now a new unsaved map.

        Returns:
            OccupancyGrid
        """

        self.occupancy_grid.clear()

        self.current_map_path = None
        self.home_waypoint = None
        self.navigation_plan = None

        self.dirty = True

        self.mapping_active = True

        return self.occupancy_grid

    # ========================================================
    # MAPPING STATE
    # ========================================================

    def stop_mapping(self):
        """
        Mark the mapping session as inactive.
        """

        self.mapping_active = False

    def mark_modified(self):
        """
        Mark the current map as changed.
        """

        self.dirty = True

    # ========================================================
    # SAVE
    # ========================================================

    def save(self):
        """
        Save the current map to its associated file.

        Raises:
            ValueError:
                If no map file is currently associated.

        Returns:
            str:
                Saved file path.
        """

        if self.current_map_path is None:

            raise ValueError(
                "No map file is associated with the current map."
            )

        return self.save_as(
            self.current_map_path
        )

    def save_as(self, file_path):
        """
        Save the current map to a new file path.

        The target path is used directly when generating metadata,
        so the saved map always contains the correct map_name.
        """

        file_path = self._normalize_map_path(
            file_path
        )

        self._write_map_file(
            file_path
        )

        self.current_map_path = file_path

        self.mapping_active = False

        self.dirty = False

        return file_path

    # ========================================================
    # OPEN
    # ========================================================

    def open(
        self,
        file_path,
    ):
        """
        Load an .orionmap file into the existing
        OccupancyGrid.

        Opening a saved map automatically stops any
        active mapping session.

        Returns:
            OccupancyGrid
        """

        file_path = self._normalize_map_path(
            file_path
        )

        metadata, occupancy_data = (
            self._read_map_file(
                file_path
            )
        )

        self._validate_metadata(
            metadata
        )

        home = self._validate_home(metadata.get("home_waypoint"))
        plan = metadata.get("navigation_plan")
        if plan is not None:
            plan = validate_plan(plan, self.occupancy_grid, home)
        self._load_occupancy_data(
            occupancy_data
        )

        self.current_map_path = file_path
        self.home_waypoint = home
        self.navigation_plan = plan

        self.dirty = False

        self.mapping_active = False

        return self.occupancy_grid

    # ========================================================
    # DELETE
    # ========================================================

    def delete(
        self,
        file_path,
    ):
        """
        Delete an .orionmap file from disk.

        If the deleted file is the currently associated map,
        the current file association is cleared.

        The in-memory occupancy grid is NOT modified.
        """

        file_path = self._normalize_map_path(
            file_path
        )

        path = Path(
            file_path
        )

        if not path.exists():

            raise FileNotFoundError(
                f"Map file does not exist: {file_path}"
            )

        if not path.is_file():

            raise ValueError(
                f"Map path is not a file: {file_path}"
            )

        path.unlink()

        if (
            self.current_map_path is not None
            and
            Path(
                self.current_map_path
            ).resolve()
            ==
            path.resolve()
        ):

            self.current_map_path = None
            self.home_waypoint = None
            self.navigation_plan = None

    # ========================================================
    # VALIDATION
    # ========================================================

    def validate(
        self,
        file_path,
    ):
        """
        Validate an .orionmap file without modifying
        the current occupancy grid.

        Returns:
            True when valid.

        Raises:
            ValueError:
                When the map package is invalid.
        """

        file_path = self._normalize_map_path(
            file_path
        )

        metadata, occupancy_data = (
            self._read_map_file(
                file_path
            )
        )

        self._validate_metadata(
            metadata
        )

        # ----------------------------------------------------
        # IMPORTANT:
        #
        # OccupancyGrid uses width_cells and height_cells.
        # It does NOT expose width / height.
        # ----------------------------------------------------

        expected_size = (
            self.occupancy_grid.width_cells
            *
            self.occupancy_grid.height_cells
        )

        if len(
            occupancy_data
        ) != expected_size:

            raise ValueError(
                "Invalid occupancy data size: "
                f"expected {expected_size} bytes, "
                f"got {len(occupancy_data)}."
            )

        valid_bytes = {
            self.UNKNOWN_BYTE,
            self.FREE_BYTE,
            self.OCCUPIED_BYTE,
        }

        invalid_bytes = (
            set(occupancy_data)
            -
            valid_bytes
        )

        if invalid_bytes:

            raise ValueError(
                "Occupancy data contains invalid values: "
                f"{sorted(invalid_bytes)}"
            )

        return True

    # ========================================================
    # FILE WRITING
    # ========================================================

    def _write_map_file(
        self,
        file_path,
    ):
        """
        Write metadata and occupancy data into an
        .orionmap ZIP package.
        """

        path = Path(
            file_path
        )

        path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        # ----------------------------------------------------
        # IMPORTANT:
        #
        # Pass the target file path so Save As generates
        # the correct map_name in metadata.
        # ----------------------------------------------------

        metadata = (
            self._build_metadata(
                file_path
            )
        )

        occupancy_data = (
            self._encode_occupancy_grid()
        )

        # ----------------------------------------------------
        # Write to a temporary file first.
        #
        # This prevents a failed save from leaving behind
        # a partially-written map file.
        # ----------------------------------------------------

        temporary_path = path.with_suffix(
            path.suffix + ".tmp"
        )

        try:

            with zipfile.ZipFile(
                temporary_path,
                mode="w",
                compression=zipfile.ZIP_DEFLATED,
            ) as archive:

                archive.writestr(
                    self.METADATA_FILENAME,
                    json.dumps(
                        metadata,
                        indent=4,
                    ),
                )

                archive.writestr(
                    self.OCCUPANCY_FILENAME,
                    occupancy_data,
                )

            os.replace(
                temporary_path,
                path,
            )

        except Exception:

            if temporary_path.exists():

                temporary_path.unlink()

            raise

    # ========================================================
    # FILE READING
    # ========================================================

    def _read_map_file(
        self,
        file_path,
    ):
        """
        Read metadata and occupancy data from an
        .orionmap package.
        """

        path = Path(
            file_path
        )

        if not path.exists():

            raise FileNotFoundError(
                f"Map file does not exist: {file_path}"
            )

        if not path.is_file():

            raise ValueError(
                f"Map path is not a file: {file_path}"
            )

        try:

            with zipfile.ZipFile(
                path,
                mode="r",
            ) as archive:

                names = set(
                    archive.namelist()
                )

                required_files = {
                    self.METADATA_FILENAME,
                    self.OCCUPANCY_FILENAME,
                }

                missing = (
                    required_files
                    -
                    names
                )

                if missing:

                    raise ValueError(
                        "Map package is missing: "
                        f"{sorted(missing)}"
                    )

                metadata_bytes = (
                    archive.read(
                        self.METADATA_FILENAME
                    )
                )

                occupancy_data = (
                    archive.read(
                        self.OCCUPANCY_FILENAME
                    )
                )

        except zipfile.BadZipFile as error:

            raise ValueError(
                "Invalid .orionmap file."
            ) from error

        try:

            metadata = json.loads(
                metadata_bytes.decode(
                    "utf-8"
                )
            )

        except (
            UnicodeDecodeError,
            json.JSONDecodeError,
        ) as error:

            raise ValueError(
                "Invalid map metadata."
            ) from error

        return (
            metadata,
            occupancy_data,
        )

    # ========================================================
    # METADATA
    # ========================================================

    def _build_metadata(
        self,
        file_path=None,
    ):
        """
        Build metadata for the map file.

        If file_path is provided, its filename is used as map_name.
        This is important for Save As, where current_map_path has not
        yet been updated at the time metadata is generated.
        """

        if file_path is None:

            file_path = self.current_map_path

        if file_path is not None:

            map_name = Path(
                file_path
            ).stem

        else:

            map_name = "unnamed"

        # ----------------------------------------------------
        # IMPORTANT:
        #
        # The MapManager attribute is:
        #
        #     self.occupancy_grid
        #
        # NOT:
        #
        #     self.grid
        #
        # ----------------------------------------------------

        grid = self.occupancy_grid

        metadata = {
            "format": self.FORMAT_NAME,

            "format_version": (
                self.FORMAT_VERSION
            ),

            "map_name": map_name,

            "resolution_m": (
                grid.resolution
            ),

            "width_cells": (
                grid.width_cells
            ),

            "height_cells": (
                grid.height_cells
            ),

            "origin_x": (
                grid.origin_x
            ),

            "origin_y": (
                grid.origin_y
            ),

            "origin_theta": 0.0,

            "unknown_value": (
                MAP_UNKNOWN
            ),

            "free_value": (
                MAP_FREE
            ),

            "occupied_value": (
                MAP_OCCUPIED
            ),
        }
        if self.home_waypoint is not None:
            metadata["home_waypoint"] = self._validate_home(self.home_waypoint)
        if self.navigation_plan is not None:
            metadata["navigation_plan"] = validate_plan(
                self.navigation_plan, self.occupancy_grid, self.home_waypoint
            )
        return metadata

    @staticmethod
    def _validate_home(home):
        if home is None:
            return None
        try:
            pose = {key: float(home[key]) for key in ("x", "y", "heading_deg")}
        except (KeyError, TypeError, ValueError, OverflowError) as error:
            raise ValueError("Invalid Home waypoint in map metadata") from error
        if not all(math.isfinite(value) for value in pose.values()):
            raise ValueError("Home waypoint must contain finite coordinates and heading")
        return pose


    def _validate_metadata(
        self,
        metadata,
    ):
        """
        Validate that a map package matches the current
        Orion occupancy-grid configuration.
        """

        if not isinstance(
            metadata,
            dict,
        ):

            raise ValueError(
                "Map metadata must be an object."
            )

        if metadata.get(
            "format"
        ) != self.FORMAT_NAME:

            raise ValueError(
                "Unsupported map format."
            )

        if metadata.get(
            "format_version"
        ) != self.FORMAT_VERSION:

            raise ValueError(
                "Unsupported map format version."
            )

        self._validate_home(metadata.get("home_waypoint"))

        grid = self.occupancy_grid

        checks = {
            "resolution_m": (
                grid.resolution
            ),

            "width_cells": (
                grid.width_cells
            ),

            "height_cells": (
                grid.height_cells
            ),

            "origin_x": (
                grid.origin_x
            ),

            "origin_y": (
                grid.origin_y
            ),

            "unknown_value": (
                MAP_UNKNOWN
            ),

            "free_value": (
                MAP_FREE
            ),

            "occupied_value": (
                MAP_OCCUPIED
            ),
        }

        for key, expected in (
            checks.items()
        ):

            actual = metadata.get(
                key
            )

            if actual != expected:

                raise ValueError(
                    f"Map metadata mismatch for "
                    f"'{key}': "
                    f"expected {expected}, "
                    f"got {actual}."
                )

    # ========================================================
    # OCCUPANCY ENCODING
    # ========================================================

    def _encode_occupancy_grid(self):
        """
        Convert the authoritative OccupancyGrid into
        compact byte representation.
        """

        grid = self.occupancy_grid

        encoded = bytearray(
            len(grid._cells)
        )

        for index, value in enumerate(
            grid._cells
        ):

            if value == MAP_UNKNOWN:

                encoded[index] = (
                    self.UNKNOWN_BYTE
                )

            elif value == MAP_FREE:

                encoded[index] = (
                    self.FREE_BYTE
                )

            elif value == MAP_OCCUPIED:

                encoded[index] = (
                    self.OCCUPIED_BYTE
                )

            else:

                raise ValueError(
                    "Invalid occupancy value "
                    f"at cell {index}: {value}"
                )

        return bytes(
            encoded
        )

    # ========================================================
    # OCCUPANCY DECODING
    # ========================================================

    def _load_occupancy_data(
        self,
        occupancy_data,
    ):
        """
        Decode occupancy bytes into the authoritative
        OccupancyGrid.
        """

        grid = self.occupancy_grid

        # ----------------------------------------------------
        # IMPORTANT:
        #
        # Use the real OccupancyGrid dimensions.
        # ----------------------------------------------------

        expected_size = (
            grid.width_cells
            *
            grid.height_cells
        )

        if len(
            occupancy_data
        ) != expected_size:

            raise ValueError(
                "Invalid occupancy data size: "
                f"expected {expected_size}, "
                f"got {len(occupancy_data)}."
            )

        # ----------------------------------------------------
        # Clear the existing map first.
        # ----------------------------------------------------

        grid.clear()

        # ----------------------------------------------------
        # Restore raw cell data.
        #
        # We intentionally restore _cells directly because
        # this is a 360,000-cell bulk operation.
        #
        # Calling set_cell() 360,000 times would be much
        # slower.
        # ----------------------------------------------------

        for index, encoded_value in enumerate(
            occupancy_data
        ):

            if encoded_value == (
                self.UNKNOWN_BYTE
            ):

                grid._cells[index] = (
                    MAP_UNKNOWN
                )

            elif encoded_value == (
                self.FREE_BYTE
            ):

                grid._cells[index] = (
                    MAP_FREE
                )

            elif encoded_value == (
                self.OCCUPIED_BYTE
            ):

                grid._cells[index] = (
                    MAP_OCCUPIED
                )

            else:

                raise ValueError(
                    "Invalid occupancy value "
                    f"at cell {index}: "
                    f"{encoded_value}"
                )

        # ----------------------------------------------------
        # Rebuild visualization/read caches.
        # ----------------------------------------------------

        self._rebuild_grid_caches()

    def _rebuild_grid_caches(self):
        """
        Rebuild OccupancyGrid visualization/read caches
        after loading raw cell data.
        """

        grid = self.occupancy_grid

        grid._occupied_cells.clear()
        grid._free_cells.clear()

        for index, value in enumerate(
            grid._cells
        ):

            grid_x = (
                index
                %
                grid.width_cells
            )

            grid_y = (
                index
                //
                grid.width_cells
            )

            cell = (
                grid_x,
                grid_y,
            )

            if value == MAP_OCCUPIED:

                grid._occupied_cells.add(
                    cell
                )

            elif value == MAP_FREE:

                grid._free_cells.add(
                    cell
                )

        grid.update_count += 1

    # ========================================================
    # PATH NORMALIZATION
    # ========================================================

    def _normalize_map_path(
        self,
        file_path,
    ):
        """
        Normalize a user-supplied map path.

        Automatically appends .orionmap when no extension
        is supplied.
        """

        if file_path is None:

            raise ValueError(
                "Map file path cannot be None."
            )

        path = Path(
            str(file_path)
        ).expanduser()

        if path.suffix.lower() != (
            self.FILE_EXTENSION
        ):

            path = path.with_suffix(
                self.FILE_EXTENSION
            )

        return str(
            path
        )


# ============================================================
# SELF TEST
# ============================================================

def run_self_test():

    import tempfile

    print("=" * 60)
    print("MAP MANAGEMENT SELF TEST")
    print("=" * 60)

    with tempfile.TemporaryDirectory() as temp_dir:

        # ----------------------------------------------------
        # 1. Create grid and manager.
        # ----------------------------------------------------

        grid = OccupancyGrid()

        manager = MapManager(
            grid
        )

        print(
            "[1] Manager created"
        )

        # ----------------------------------------------------
        # 2. Start new mapping.
        # ----------------------------------------------------

        manager.start_new_mapping()

        assert manager.mapping_active
        assert manager.dirty
        assert not manager.has_map_file

        print(
            "[2] New mapping state OK"
        )

        # ----------------------------------------------------
        # 3. Insert test data.
        # ----------------------------------------------------

        grid.set_cell(
            10,
            10,
            MAP_OCCUPIED,
        )

        grid.set_cell(
            20,
            20,
            MAP_FREE,
        )

        manager.mark_modified()

        print(
            "[3] Test map data inserted"
        )

        # ----------------------------------------------------
        # 4. Save.
        # ----------------------------------------------------

        map_path = os.path.join(
            temp_dir,
            "test_room.orionmap",
        )

        saved_path = manager.save_as(
            map_path
        )

        assert os.path.exists(
            saved_path
        )

        assert not manager.dirty

        print(
            "[4] Save OK"
        )

        # ----------------------------------------------------
        # 4A. Verify saved metadata.
        # ----------------------------------------------------

        with zipfile.ZipFile(
            saved_path,
            mode="r",
        ) as archive:

            metadata = json.loads(
                archive.read(
                    manager.METADATA_FILENAME
                ).decode("utf-8")
            )

        assert (
            metadata["map_name"]
            ==
            "test_room"
        )

        assert (
            metadata["format"]
            ==
            manager.FORMAT_NAME
        )

        assert (
            metadata["format_version"]
            ==
            manager.FORMAT_VERSION
        )

        assert (
            metadata["resolution_m"]
            ==
            grid.resolution
        )

        assert (
            metadata["width_cells"]
            ==
            grid.width_cells
        )

        assert (
            metadata["height_cells"]
            ==
            grid.height_cells
        )

        print(
            "[4A] Metadata OK"
        )

        # ----------------------------------------------------
        # 5. Validate.
        # ----------------------------------------------------

        assert manager.validate(
            saved_path
        )

        print(
            "[5] Validation OK"
        )

        # ----------------------------------------------------
        # 6. Load into a new grid.
        # ----------------------------------------------------

        loaded_grid = OccupancyGrid()

        loaded_manager = MapManager(
            loaded_grid
        )

        loaded_manager.open(
            saved_path
        )

        assert (
            loaded_grid.get_cell(
                10,
                10,
            )
            ==
            MAP_OCCUPIED
        )

        assert (
            loaded_grid.get_cell(
                20,
                20,
            )
            ==
            MAP_FREE
        )

        assert (
            loaded_grid.count_cells(
                MAP_OCCUPIED
            )
            ==
            1
        )

        assert (
            loaded_grid.count_cells(
                MAP_FREE
            )
            ==
            1
        )

        assert (
            loaded_manager.current_map_name
            ==
            "test_room"
        )

        assert (
            loaded_manager.has_map_file
        )

        assert (
            not loaded_manager.dirty
        )

        assert (
            not loaded_manager.mapping_active
        )

        print(
            "[6] Load OK"
        )

        # ----------------------------------------------------
        # 7. Delete.
        # ----------------------------------------------------

        loaded_manager.delete(
            saved_path
        )

        assert not os.path.exists(
            saved_path
        )

        assert not loaded_manager.has_map_file

        print(
            "[7] Delete OK"
        )

    print("=" * 60)
    print(
        "ALL MAP MANAGEMENT TESTS PASSED"
    )
    print("=" * 60)


if __name__ == "__main__":

    run_self_test()