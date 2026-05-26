"""
config.py — all tunable constants for the XGO-Mini pick-up task.
"""

# ── Network ───────────────────────────────────────────────────────────
LISTEN_PORT = 4999          
COMPUTER_IP = '10.182.211.26' 
COMPUTER_PORT = 5000         

COORD_SOURCE = 'rest'        
COORD_FILE_PATH = '/tmp/trash_coords.json'
COORD_POLL_INTERVAL = 2.0    

# ── REST API ────────────────────────────────────────────────────────
REST_API_GARBAGE     = 'http://10.182.211.26:4999/api/garbage' 
REST_API_BASKET     = 'http://10.182.211.26:4999/api/basket'  
REST_API_TIMEOUT = 10.0  
REST_API_KEY     = ''    

# ── Navigation ────────────────────────────────────────────────────────
FORWARD_SPEED       = 18    
FORWARD_SPEED_MS    = 0.18  

CAMERA_RANGE        = 0.26 
STOP_BEFORE_TARGET_M = 0.25 
GRASP_THRESHOLD     = 0.10  
BASKET_THRESHOLD    = 0.05  

# TIGHTENED: Forces the robot to stop and pivot if off by more than 5 degrees
STOP_AND_TURN_DEG   = 5.0   
ALIGN_THRESHOLD_DEG = 2.0   

# CALIBRATION: If robot drifts LEFT, increase this (e.g., to 7.0). 
# If RIGHT, decrease it (e.g., to 5.0).
HEADING_OFFSET_DEG  = 0.0   

MAX_TURN_CMD        = 25    
TURN_VYAW           = 60    
LOOP_DT             = 0.10  

# ── Camera approach ───────────────────────────────────────────────────
CAM_APPROACH_SPEED    = 14    
CAM_APPROACH_SPEED_MS = 0.04  
CAM_STOP_CY_FRAC      = 0.82  
CAM_LOST_RETRIES      = 25    

# ── Arm ───────────────────────────────────────────────────────────────
ARM_REACH_X  =  88      
ARM_Z_SCALE  = 800.0    
ARM_Z_OFFSET = -200     
ARM_HOME_X   =   0      
ARM_HOME_Z   =   0      
CLAW_OPEN    =   0
CLAW_CLOSED  = 255      

# ── Final Forward Step ────────────────────────────────────────────────
FINAL_STEP_SPEED = 14    
FINAL_STEP_TIME  = 0.3   

# ── Body pose ─────────────────────────────────────────────────────────
BODY_HEIGHT_NORMAL = 105    
BODY_HEIGHT_CROUCH =  75    
BODY_PITCH_GRASP   =  10    

# ── Camera ────────────────────────────────────────────────────────────
CAMERA_INDEX  = 0       
CAMERA_WIDTH  = 320     
CAMERA_HEIGHT = 240

OBJ_HSV_LOWER = (110, 50, 40)   
OBJ_HSV_UPPER = (165, 255, 255) 

OBJ_MIN_AREA = 100      

# ── Vision — Phase 1: SCAN ────────────────────────────────────────────
CAMERA_HFOV_DEG         = 62.2 
VISUAL_SCAN_STEP_DEG    =  4   
VISUAL_SCAN_MAX_DEG     = 96   
VISUAL_SCAN_LOOK_FRAMES =  14  
VISUAL_SCAN_FRAME_SLEEP = 0.10 
VISUAL_SCAN_PASSES      =  2   
VISUAL_REACQUIRE_ANGLE_DEG = 10 
VISUAL_REACQUIRE_TRIES  =  3   

VISUAL_BACKUP_STEPS     = 7      
VISUAL_BACKUP_SPEED     = -14    
VISUAL_BACKUP_TIME      = 0.35    

# ── Vision — Size gate before pickup ─────────────────────────────────
VISUAL_MIN_GRASP_AREA       = 100   
VISUAL_SIZE_APPROACH_STEPS  = 1     
VISUAL_SIZE_STEP_SPEED      = 14    
VISUAL_SIZE_STEP_TIME       = 0.15  
VISUAL_SIZE_MAX_APPROACHES  = 2     

# ── Vision — Phase 2: SERVO ───────────────────────────────────────────
VISUAL_H_TOLERANCE       = 0.17  
VISUAL_CY_TARGET_FRAC    = 0.96
VISUAL_CY_TOLERANCE      = 0.02  

VISUAL_SERVO_TURN_ONLY_H = 0.45  
VISUAL_TURN_SPEED_MAX    = 15    
VISUAL_APPROACH_SPEED    = 12    

VISUAL_SERVO_ITER        = 60    
VISUAL_SERVO_DT          = 0.08  

QUICK_DETECT_FRAMES = 6          
QUICK_DETECT_SLEEP  = 0.1
