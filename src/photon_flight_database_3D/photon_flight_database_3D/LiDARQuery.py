import rclpy
from rclpy.node import Node
import psycopg2
import os
from dotenv import load_dotenv
import glob
import hashlib 

from std_msgs.msg import Bool

load_dotenv()

#credit https://www.geeksforgeeks.org/python/execute-postgresql-stored-procedure-and-function-in-python/

class QuerySubscriber(Node):

    LAS_PATH = "/home/punished_venom/DroneControls/3D_Flight_PointCloud.las"
    LAS_FILE = max(glob.glob(LAS_PATH), 
               key=os.path.getctime)
    
    def __init__(self):
        super().__init__('Query_subscriber')
        self.subscription = self.create_subscription(
            Bool,
            'internet_connection',
            self.listener_callback,
            10)
        self.done = False

    def listener_callback(self, msg):
        if msg.data and not self.done:
            self.done = self.query_database()

    def query_database(self):
        connector = None
        engine = None
        try:
            connector = psycopg2.connect(
                os.environ['DATABASE_URL'],
                password=os.environ['PASS'])
            
            user_email = input("Please enter your user email: ")
            map_name = input("Give map a name: ")
            engine = connector.cursor()

            self.get_logger().info("Database connected.. verifying userid and calling stored procedures..")
            
            engine.execute("CALL get_user_id_by_email(%s)", [user_email])
            
            result_id = engine.fetchone()
            if result_id:
               user_id = result_id
            
            self.get_logger().info("Creating map for most recent flight...")


            # setting others to none since we dont description, coordinates or anything else for now
            map_params = [user_id, map_name, None, None, None, None]
            engine.execute("CALL create_map(%s, %s, %s, %s, %s, %s, NULL)", map_params)
            self.get_logger().info("Map successfully created!")
            result = engine.fetchone()
            if result: 
                map_data = result[0]
                map_id = map_data['map_id']
                self.get_logger().info(f"Map created with ID: {map_id}")
          
            with open(self.LAS_PATH, 'rb') as f:
                 file_data = f.read()
                 
            sha256 = hashlib.sha256(file_data).hexdigest()
            self.get_logger().info("Uploading LiDAR data associated with Map")
            
            
            lidar_params = [user_id, map_id, str(self.LAS_PATH), "LAS", file_data, sha256]
            engine.execute("CALL create_lidar_upload(%s, %s, %s, %s, %s, %s, NULL)", lidar_params)
            
            # postgres needs explicit commit to perist changes
            connector.commit()
            
            self.get_logger().info("LiDAR data successfully loaded!")
            
            

            return True

        except (Exception, psycopg2.DatabaseError) as error:
            self.get_logger().error(f"Cant connect to the DB or the stored procedure failed: {error}")
            return False

        finally:

            if engine:
                engine.close()
            if connector:
                connector.close()
                self.get_logger().info("DB connection closed :D")



def main(args=None):
    rclpy.init(args=args)
    query_node = QuerySubscriber()
    while rclpy.ok() and not query_node.done:
        rclpy.spin_once(query_node)
    query_node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()