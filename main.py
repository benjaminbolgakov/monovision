import programs.calibratecamera
import programs.camerafeed
import programs.capturephoto
import programs.recordvideo
import programs.slamvideo
import programs.videosource
from programs.pfilter import program_pfilter

import argparse

import monov.printer as printer

def verify_config():
    # Check for existing configuration file
    config_exists = os.path.isfile('config.json')
    config = None
    if config_exists:
        with open('config.json') as conf_file:
            config = json.load(conf_file)
        printer.print_config(config)
    else:
        print("\nNo existing configuration file (config.json) found.")
        print("Create one with option '5) Configure'\n")
    return config

def run_camera_feed():
    programs.camerafeed.camera_feed()

def run_video_source():
    pass

def run_record_video():
    pass

def run_capture_photo():
    pass

def run_configure():
    pass

def run_particle_filter():
    program_pfilter()

def menu():
    menu_options = {
        "1": ("Camera Feed", run_camera_feed),
        "2": ("Video Source", run_video_source),
        "3": ("Record Video", run_record_video),
        "4": ("Capture Photo", run_capture_photo),
        "5": ("Particle Filter", run_particle_filter),
        "6": ("Configure", run_configure)
    }

    while True:
        printer.clear_screen()
        # config = verify_config()
        printer.print_menu(menu_options)
        choice = input("Select: ").strip().lower()

        if choice == 'q':
            break
        elif choice in menu_options:
            selected = menu_options[choice][1]
            selected()
        else:
            print("Invalid choice!")

def parse_args():
    parser = argparse.ArgumentParser(
        description="Template script demonstrating argparse usage."
    )
    parser.add_argument(
        "-v", "--verbose",
        action="store_true",
        help="Enable verbose output."
    )
    parser.add_argument(
        "-p", "--program",
        choices=["camera_feed", "video_source", "record_video", "capture_photo", "particle_filter"],
        default="menu",
        help="Program to run."
    )
    parser.add_argument(
        "-c", "--calibration",
        type=str,
        help="Path to camera calibration file."
    )
    return parser.parse_args()

if __name__ == "__main__":
    args = parse_args()
    if args.program == "camera_feed":
        run_camera_feed()
    elif args.program == "video_source":
        run_video_source()
    elif args.program == "record_video":
        run_record_video()
    elif args.program == "capture_photo":
        run_capture_photo()
    elif args.program == "particle_filter":
        run_particle_filter()
    else:
        menu()
