"""
ASCII Maze Parser for MicroMouse SLAM

Parses ASCII maze representations into structured data for visualization.

Typical ASCII format:
+---+---+---+
|       |   |
+   +   +   +
|   |       |
+---+---+---+

Where:
- '+' represents posts/corners
- '-' represents horizontal walls
- '|' represents vertical walls
- ' ' represents open space

Output structure:
{
    "width": int,      # Number of cells horizontally
    "height": int,     # Number of cells vertically
    "cells": [[...]],  # 2D array of cell data
    "walls": {
        "horizontal": [[bool]],  # Wall presence above each cell
        "vertical": [[bool]]     # Wall presence to left of each cell
    }
}

# Thanks Claude, Thanks Vibecode
"""
from pathlib import Path
from typing import Dict, List, Tuple, Optional
from dataclasses import dataclass

@dataclass
class MazeCell:
    """Represents a single cell in the maze"""
    x: int
    y: int
    north_wall: bool
    south_wall: bool
    east_wall: bool
    west_wall: bool
    visited: bool = False

class MazeStructure:
    """ Structured representation of maze"""
    def __init__(self, width: int, height: int):
        self.width = width
        self.height = height
        self.cells: List[List[MazeCell]] = []
        self.start_pos: Optional[Tuple[int, int]] = None # Union
        self.goal_positions: List[Tuple[int, int]] = [] # Indexed, list
        self._init_cells()

    def _init_cells(self):
        """ Loop through ASCII for height and width generate cells. """
        for i in range(self.height):
            row = []
            for k in range(self.width):
                row.append(MazeCell
                           (x=k, y=i,
                            north_wall=False,
                            south_wall=False,
                            east_wall=False,
                            west_wall=False
                        ))
            self.cells.append(row)

    def get_cell(self, x: int, y: int) -> Optional[MazeCell]:
        """ Get cell at coordinates. """
        if 0 <= x < self.width and 0 <= y < self.height:
            return self.cells[y][x]
        return None
    
    def to_dict(self) -> Dict:
        """ Convert dictionary format for JSON serialization """
        result = {
            "width": self.width,
            "height": self.height,
            "cells": [
                [
                    {
                        "x": cell.x,
                        "y": cell.y,
                        "walls": {
                            "north": cell.north_wall,
                            "south": cell.south_wall,
                            "east": cell.east_wall,
                            "west": cell.west_wall
                        },  
                        "visited": cell.visited
                    }
                    for cell in row
                ]
                for row in self.cells
            ]
        }

        if self.start_pos:
            result["start"] = {"x": self.start_pos[0], "y": self.start_pos[1]}
        
        if self.goal_positions:
            result["goals"] = [
                {"x":x, "y":y} for x,y in self.goal_positions
                ]
        return result
    
class ASCIIParser:
    """
        Parses ASCII maze files into structured maze data.
        
        Supports micromouse ASCII formats:
        Format 1 (classic):     Format 2 (micromouseonline):
        +---+---+               o---o---o
        |   |   |               |   |   |
        +---+---+               o---o---o
        
        - Posts: '+' or 'o'
        - Horizontal walls: '-', '―', '─'
        - Vertical walls: '|', '│'
        - Spaces: ' '
        - Special markers: 'S' (start), 'G' (goal)
    """
    def __init__(self):
        self.h_wall_chars = {'-', '―', '─', '='}
        self.v_wall_chars = {'|', '│', '║'}
        self.post_chars = {'+', 'o', 'O'}
        self.special_chars = {'S', 'G', 's', 'g'}  # Start and Goal markers

    def parse_file(self, filepath: Path) -> MazeStructure:
        """
        Parse the ASCII maze files from JSON

        :args: filepath: Path to ASCII mazes.
        :return: MazeStructure object.
        """
        if not filepath.exists():
            raise FileNotFoundError(f"Maze file not found in data: {filepath}")
        
        content = filepath.read_text('utf-8')
        return self.parse_string(content)
    
    def parse_string(self, ascii_maze: str) -> MazeStructure:
        """
        Docstring for parse_string
        
        :args: ascii_maze - String containing ASCII maze representation. 
        :return: MazeStructure object
        """
        lines = ascii_maze.strip().split('\n')
        lines = [line.rstrip() for line in lines if line.strip()]

        if not lines:
            raise ValueError("empty maze")
        
        # Note: Verify
        # Format
        # width = (len(first_line) - 1)//4
        # height = (len(lines) - 1)//2
        width, height = self._calculate_dimensions(lines)

        maze = MazeStructure(width, height)
        
        # Parse walls
        self._parse_walls(lines, maze)
        
        return maze
    
    def _calculate_dimensions(self, lines: List[str]) -> Tuple[int,int]:
        """
        Calculate dimensions from the ASCII lines.

        Handling of two formats:
        1. Standard: o---o---o (4 char per cell)
        2. Compact: +---+---+ (4 char per cell)
        """       
        # Find longest line for determining width
        max_line_length = max(len(line) for line in lines)

        # Find posts in first line for indicator. (from __init__)
        # Need to verify this.
        first_line = lines[0]
        post_count = sum(1 for c in first_line if c in self.post_chars)

        """ 
        width = (len(lines[0]) - 1) // 4
        height = (len(lines) - 1) // 2

        if width <= 0 or height <= 0:
            raise ValueError("Invalid maze dimensions")    
        """

        # Width = number of cells = posts - 1
        width = max(1, post_count - 1)
        
        # Calculate height by counting cell rows
        # Cell rows are the odd-indexed lines (1, 3, 5, ...)
        # that contain vertical walls or special characters
        height = 0
        for i in range(1, len(lines), 2):
            if i < len(lines):
                height += 1
        
        return width, height
    
    def _parse_walls(self, lines: List[str], maze: MazeStructure):
        """
        Parse wall information from ASCII lines into maze structure.
        
        Wall parsing logic:
        - Line 0, 2, 4... are wall rows (horizontal walls)
        - Line 1, 3, 5... are cell rows (vertical walls)
        
        Also detects special markers:
        - 'S' or 's' for start position
        - 'G' or 'g' for goal positions
        """
        for line_idx, line in enumerate(lines):
            if line_idx == 0:
                # Top wall row - north walls for first row of cells
                self._parse_top_walls(line, maze)
            elif line_idx % 2 == 0:
                # Even lines (2, 4, 6...) are horizontal wall rows
                cell_row = (line_idx // 2) - 1
                self._parse_horizontal_wall_row(line, maze, cell_row)
            else:
                # Odd lines (1, 3, 5...) are cell rows with vertical walls
                cell_row = line_idx // 2
                self._parse_vertical_wall_row(line, maze, cell_row)
                # Also check for special markers in this row
                self._parse_special_markers(line, maze, cell_row)
    
    def _parse_top_walls(self, line: str, maze: MazeStructure):
        """Parse the top boundary walls (north walls of first row)"""
        for col in range(maze.width):
            # Check position: post + col * 4 + 1 (center of wall segment)
            pos = 1 + col * 4
            if pos < len(line) and line[pos] in self.h_wall_chars:
                cell = maze.get_cell(col, 0)
                if cell:
                    cell.north_wall = True
    
    def _parse_horizontal_wall_row(
        self, 
        line: str, 
        maze: MazeStructure, 
        cell_row: int
    ):
        """
        Parse horizontal walls between cell rows.
        These are south walls for the row above, north walls for the row below.
        """
        for col in range(maze.width):
            pos = 1 + col * 4
            has_wall = pos < len(line) and line[pos] in self.h_wall_chars
            
            # Set south wall for cell above
            if cell_row >= 0:
                cell_above = maze.get_cell(col, cell_row)
                if cell_above:
                    cell_above.south_wall = has_wall
            
            # Set north wall for cell below
            if cell_row + 1 < maze.height:
                cell_below = maze.get_cell(col, cell_row + 1)
                if cell_below:
                    cell_below.north_wall = has_wall
    
    def _parse_vertical_wall_row(
        self, 
        line: str, 
        maze: MazeStructure, 
        cell_row: int
    ):
        """
        Parse vertical walls in a cell row.
        These define east/west walls for cells.
        """
        if cell_row >= maze.height:
            return
        
        # Check leftmost wall (west wall of first cell)
        if len(line) > 0 and line[0] in self.v_wall_chars:
            cell = maze.get_cell(0, cell_row)
            if cell:
                cell.west_wall = True
        
        # Check internal and rightmost walls
        for col in range(maze.width):
            # Position of wall to the right of this cell
            pos = 4 * (col + 1)
            
            if pos < len(line) and line[pos] in self.v_wall_chars:
                # Set east wall for current cell
                cell = maze.get_cell(col, cell_row)
                if cell:
                    cell.east_wall = True
                
                # Set west wall for cell to the right
                if col + 1 < maze.width:
                    cell_right = maze.get_cell(col + 1, cell_row)
                    if cell_right:
                        cell_right.west_wall = True
    
    def _parse_special_markers(
        self,
        line: str,
        maze: MazeStructure,
        cell_row: int
    ):
        """
        Parse special markers like Start (S) and Goal (G) positions.
        
        These markers appear in the cell interior, typically centered.
        """
        if cell_row >= maze.height:
            return
        
        for col in range(maze.width):
            # The center of each cell is at: 1 + col * 4 + 2 = 3 + col * 4
            # But we'll check a range around the cell center
            start_pos = col * 4 + 1
            end_pos = start_pos + 3
            
            for pos in range(start_pos, min(end_pos + 1, len(line))):
                char = line[pos]
                
                if char in {'S', 's'}:
                    maze.start_pos = (col, cell_row)
                elif char in {'G', 'g'}:
                    if (col, cell_row) not in maze.goal_positions:
                        maze.goal_positions.append((col, cell_row))


def parse_maze_file(filepath: Path) -> MazeStructure:
    """
    Convenience function to parse a maze file.
    
    Args:
        filepath: Path to ASCII maze file
        
    Returns:
        MazeStructure object
    """
    parser = ASCIIParser()
    return parser.parse_file(filepath)


def parse_maze_string(ascii_maze: str) -> MazeStructure:
    """
    Convenience function to parse a maze string.
    
    Args:
        ascii_maze: ASCII maze as string
        
    Returns:
        MazeStructure object
    """
    parser = ASCIIParser()
    return parser.parse_string(ascii_maze)
