import tkinter as tk
from tkinter import messagebox
from heapq import heappush, heappop

ROWS = 10
COLS = 10
CELL_SIZE = 50


#Cell-state CODES being assigned !
EMPTY = 0
OBSTACLE = 1
START = 2
GOAL = 3
PATH = 4
VISITED = 5

COLORS = {
    EMPTY: "white",
    OBSTACLE: "black",
    START: "green",
    GOAL: "red",
    PATH: "yellow",
    VISITED: "lightblue",
}

class LostItemFinder:
    def __init__(self, root):
        #root is the main window of the application
        self.root = root
        self.root.title("Smart Lost Item Finder - A* Search")


        #Canvas is the drawing area where the grid will be displayed
        self.canvas = tk.Canvas(root, width=COLS * CELL_SIZE, height=ROWS * CELL_SIZE)
        self.canvas.pack(pady=10)

        #Grid is a 2D list that represents the grid
        self.grid = [[EMPTY for _ in range(COLS)] for _ in range(ROWS)]

        #Start and goal are the positions of the start and goal nodes
        self.start = None
        self.goal = None

        #Mode is the current state of the application
        self.mode = START

        #Info label to display the current mode
        self.info_label = tk.Label(root, text="Mode: Place START")
        self.info_label.pack()

        #Button frame to hold the buttons
        button_frame = tk.Frame(root)
        button_frame.pack(pady=10)

        #Buttons to set the mode
        tk.Button(button_frame, text="Place Start", command=lambda: self.set_mode(START)).grid(row=0, column=0, padx=5)
        tk.Button(button_frame, text="Place Lost Item", command=lambda: self.set_mode(GOAL)).grid(row=0, column=1, padx=5)
        tk.Button(button_frame, text="Place Obstacles", command=lambda: self.set_mode(OBSTACLE)).grid(row=0, column=2, padx=5)
        tk.Button(button_frame, text="Find Item", command=self.run_astar).grid(row=0, column=3, padx=5)
        tk.Button(button_frame, text="Reset", command=self.reset_grid).grid(row=0, column=4, padx=5)

        #Bind the click event to the handle_click method
        self.canvas.bind("<Button-1>", self.handle_click)

        #Draw the grid
        self.draw_grid()

    #Set the mode of the application
    def set_mode(self, mode):
        self.mode = mode
        text = {
            START: "Mode: Place START",
            GOAL: "Mode: Place LOST ITEM",
            OBSTACLE: "Mode: Place OBSTACLES"
        }
        self.info_label.config(text=text[mode])

    #Handle the click event
    def handle_click(self, event):
        #Calculate the row and column of the clicked cell
        row = event.y // CELL_SIZE
        col = event.x // CELL_SIZE

        #Check if the clicked cell is within the grid
        if not (0 <= row < ROWS and 0 <= col < COLS):
            return

        #Handle the click event based on the current mode
        if self.mode == START:
            #If there is already a start node, remove it
            if self.start:
                old_r, old_c = self.start
                self.grid[old_r][old_c] = EMPTY
            #Set the new start node
            self.start = (row, col)
            self.grid[row][col] = START

        elif self.mode == GOAL:
            #If there is already a goal node, remove it
            if self.goal:
                old_r, old_c = self.goal
                self.grid[old_r][old_c] = EMPTY
            #Set the new goal node
            self.goal = (row, col)
            self.grid[row][col] = GOAL

        elif self.mode == OBSTACLE:
            #If the cell is empty, make it an obstacle
            if self.grid[row][col] == EMPTY:
                self.grid[row][col] = OBSTACLE
            #If the cell is an obstacle, remove it
            elif self.grid[row][col] == OBSTACLE:
                self.grid[row][col] = EMPTY

        #Draw the grid
        self.draw_grid()


    #Draw the grid
    def draw_grid(self):
        #Clear the canvas
        self.canvas.delete("all")
        #Draw the grid
        for r in range(ROWS):
            for c in range(COLS):
                #Calculate the coordinates of the cell
                x1 = c * CELL_SIZE
                y1 = r * CELL_SIZE
                x2 = x1 + CELL_SIZE
                y2 = y1 + CELL_SIZE
                #Draw the cell
                self.canvas.create_rectangle(
                    #Coordinates of the cell
                    x1, y1, x2, y2,
                    #Color of the cell
                    fill=COLORS[self.grid[r][c]],
                    #Outline of the cell
                    outline="gray"
                )

    #Heuristic function
    def heuristic(self, a, b):
        #a and b are the coordinates of the two nodes
        #Manhattan distance : |x1 - x2| + |y1 - y2| tells that the shortest path is the sum of the absolute differences of the coordinates and is taken as the estimated cost to reach the goal
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    #Get the neighbors of a node
    def neighbors(self, node):
        #r and c are the coordinates of the node
        r, c = node
        #Directions are the possible moves : up, down, left, right
        directions = [(1, 0), (-1, 0), (0, 1), (0, -1)] # Here (1,0) means move 1 step down and 0 steps right, (-1,0) means move 1 step up and 0 steps right, (0,1) means move 0 steps down and 1 step right, (0,-1) means move 0 steps down and 1 step left
        result = [] # result is the list of neighbors
        
        #Check if the neighbor is within the grid and is not an obstacle
        for dr, dc in directions: 
            nr, nc = r + dr, c + dc
            if 0 <= nr < ROWS and 0 <= nc < COLS:
                #If the neighbor is not an obstacle, add it to the list of neighbors
                if self.grid[nr][nc] != OBSTACLE:
                    result.append((nr, nc))
        #Return the list of neighbors
        return result


    #Run the A* search algorithm
    def run_astar(self):
        #Check if the start and goal nodes are placed
        if not self.start or not self.goal:
            #If the start or goal node is not placed, show an error message
            messagebox.showerror("Error", "Please place both START and LOST ITEM.")
            return

        #Reset the grid
        for r in range(ROWS):
            for c in range(COLS):
                if self.grid[r][c] in (PATH, VISITED):
                    self.grid[r][c] = EMPTY

        #Initialize the open set with the start node
        open_set = [] # open_set is the list of nodes to be visited
        heappush(open_set, (0, self.start)) # heappush is used to add the start node to the open set

        #Initialize the came_from dictionary
        came_from = {} # came_from is the dictionary of nodes that have been visited
        #Initialize the g_score dictionary : contains the cost to reach the node from the start node
        g_score = {self.start: 0}

        #Initialize the visited_order list
        visited_order = []

        #While the open set is not empty
        while open_set:
            #Pop the node with the lowest f_score from the open set
            _, current = heappop(open_set)

            #If the current node is not the start or goal node, add it to the visited_order list
            if current != self.start and current != self.goal:
                visited_order.append(current)

            #If the current node is the goal node, animate the search
            if current == self.goal:
                #Animate the search : means showing the path from the start node to the goal node
                self.animate_search(visited_order, came_from)
                return

            #For each neighbor of the current node
            for neighbor in self.neighbors(current):
                #Calculate the tentative g_score
                tentative_g = g_score[current] + 1
      
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, self.goal)
                    heappush(open_set, (f_score, neighbor))

        messagebox.showinfo("Result", "No path found to the lost item.")

    def animate_search(self, visited_order, came_from):
        def show_visited(index=0):
            if index < len(visited_order):
                r, c = visited_order[index]
                if self.grid[r][c] == EMPTY:
                    self.grid[r][c] = VISITED
                self.draw_grid()
                self.root.after(150, lambda: show_visited(index + 1))
            else:
                self.show_final_path(came_from)

        show_visited()

    def show_final_path(self, came_from):
        current = self.goal
        path = []

        while current in came_from:
            path.append(current)
            current = came_from[current]

        path.reverse()

        def animate_path(index=0):
            if index < len(path):
                r, c = path[index]
                if (r, c) != self.goal:
                    self.grid[r][c] = PATH
                self.draw_grid()
                self.root.after(200, lambda: animate_path(index + 1))
            else:
                steps = len(path)
                messagebox.showinfo("Path Found", f"Lost item found in {steps} steps!")

        animate_path()

    def reset_grid(self):
        self.grid = [[EMPTY for _ in range(COLS)] for _ in range(ROWS)]
        self.start = None
        self.goal = None
        self.draw_grid()
        self.info_label.config(text="Mode: Place START")


if __name__ == "__main__":
    root = tk.Tk()
    app = LostItemFinder(root)
    root.mainloop()
