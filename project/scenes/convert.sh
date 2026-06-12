#!/bin/bash
export PYTHONUNBUFFERED=1

INPUT_FILE="$1"
FPS=30

if [ ! -f "$INPUT_FILE" ]; then
    echo "Bash Error: Cannot find $INPUT_FILE"
    exit 1
fi

while IFS= read -r folder || [ -n "$folder" ]; do
    folder="${folder//$'\r'/}"
    if [ -z "$folder" ] || [ ! -d "$folder" ]; then continue; fi

    FOLDER_NAME=$(basename "$folder")
    OUTPUT_FILE="$folder/${FOLDER_NAME}.mov"

    echo "Processing Folder: $folder"

    # ProRes 4444 (Profile 4) is perfect for Kdenlive transparency
    ffmpeg -y -framerate "$FPS" -pattern_type glob -i "$folder/frame_*.png" \
           -c:v prores_ks -profile:v 4 -pix_fmt yuva444p10le "$OUTPUT_FILE" -loglevel error

    if [ $? -eq 0 ]; then
        echo "✅ Created: ${FOLDER_NAME}.mov"
    else
        echo "❌ FFmpeg Error in: $FOLDER_NAME"
    fi
done < "$INPUT_FILE"