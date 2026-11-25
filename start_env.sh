docker run --rm \
    -v $PWD/esp-drone:/project \
    -w /project \
    --device=/dev/ttyUSB0 \
    --group-add $(getent group uucp | cut -d':' -f3) \
    -u $UID \
    -e HOME=/tmp \
    -it espressif/idf:release-v5.0
