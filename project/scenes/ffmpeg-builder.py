import sys
import subprocess
import os

def main():
    if len(sys.argv) < 2:
        print("Python Error: Missing input.txt path", flush=True)
        sys.exit(1)
        
    input_txt = sys.argv[1]
    script_dir = os.path.dirname(os.path.abspath(__file__))
    bash_script = os.path.join(script_dir, "convert.sh")
    
    if not os.path.exists(bash_script):
        print(f"Python Error: {bash_script} not found", flush=True)
        sys.exit(1)

    os.chmod(bash_script, 0o755)
    
    try:
        # result.stdout and result.stderr are captured and sent back to Godot
        result = subprocess.run([bash_script, input_txt], capture_output=True, text=True, check=True)
        print(result.stdout, flush=True)
    except subprocess.CalledProcessError as e:
        print(f"Python Error: {e.stderr}", flush=True)
        sys.exit(1)

if __name__ == "__main__":
    main()