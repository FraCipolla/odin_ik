import os

# Define the root directory of your project and the output file
project_dir = "./ik"
output_file = "combined_codebase.txt"

# File extensions you want to include
valid_extensions = ('.py', '.js', '.ts', '.html', '.css', '.java', '.cpp', '.h', '.cs', '.go', '.hpp', '.c', '.odin')
# Folders you want to ignore
ignore_folders = {'node_modules', '.git', 'venv', '__pycache__', 'dist', 'build'}

with open(output_file, 'w', encoding='utf-8') as outfile:
    for root, dirs, files in os.walk(project_dir):
        # Modify dirs in-place to skip ignored folders
        dirs[:] = [d for d in dirs if d not in ignore_folders]
        
        for file in files:
            if file.endswith(valid_extensions):
                file_path = os.path.join(root, file)
                relative_path = os.path.relpath(file_path, project_dir)
                
                # Write a clear header for Gemini to understand the file structure
                outfile.write(f"\n\n{'='*40}\n")
                outfile.write(f"FILE: {relative_path}\n")
                outfile.write(f"{'='*40}\n\n")
                
                try:
                    with open(file_path, 'r', encoding='utf-8', errors='ignore') as infile:
                        outfile.write(infile.read())
                except Exception as e:
                    outfile.write(f"[Error reading file: {str(e)}]")

print(f"Success! Upload {output_file} directly to Gemini.")
