using System.Drawing;
using ABB.Robotics.Math;
using ABB.Robotics.RobotStudio.Stations;
using ABB.Robotics.RobotStudio.Stations.Forms;
namespace MA6212;
// Portable Smart Component code behind. No controller authentication or direct motion.
public sealed class CellLogic : SmartComponentCodeBehind
{
 // Configurable stop-and-go geometry. Defaults match the saved project: +X feed, 0.45 m at 0.5 m/s.
 // Travelled TCP graphics are embedded in this component; no separate Add-In is required.
 // All geometry/feed properties are read and validated once per simulation start.
 // Changing these properties REQUIRES resynchronizing fixture geometry and controller
 // target data and then repeating actual reachability/collision/run verification.
 // This component commands no robot motion and performs no controller authentication.
 // Belt/roller animation is kinematic; no moving-belt tracking or drive dynamics.
 static readonly double[] DX={2.8709,-5.4536,-.5506,8.9154,2.9237,-3.1909};
 static readonly double[] DY={4.6071,2.2706,-1.9657,5.6447,-.9632,5.8153};
 static Matrix4 T(double x,double y,double z)=>new(new Vector3(x,y,z));
 static Matrix4 R(double a)=>new(Vector3.YVector,a); static Matrix4 Flat=>new(Vector3.XVector,-System.Math.PI/2);
 static Matrix4 Top=>T(.09880835149278244,0,.17854446224960327)*R(System.Math.PI/4)*new Matrix4(Vector3.XVector,System.Math.PI);
 static Matrix4 Z(double a)=>new(Vector3.ZVector,a);
 static Matrix4 Grip(double deg){double a=deg*System.Math.PI/180;return T(.1925*(1-System.Math.Cos(a)),-.1075,.1925*System.Math.Sin(a))*Flat;}
 static Matrix4 First=>Grip(-5);static Matrix4 Second=>Grip(35);
 static Matrix4 Box(State st,int id){int row=(id-1)/3;double sign=row==0?1:-1;return st.BoxShift*T((id-1)%3*st.PitchX-st.PitchX-sign*.0141346419,st.BoxCentreY+(row==0?-.5:.5)*st.PitchY-sign*.0498226662,st.BoxDatumZ)*Z(System.Math.PI/12+row*System.Math.PI)*Flat;}
 static Matrix4 FeedShift(State st,double distance)=>st.FeedAxis==0?T(distance*st.FeedSign,0,0):T(0,distance*st.FeedSign,0);
 static double Scalar(SmartComponent c,string name){
  if(!c.Properties.Contains(name))throw new Exception("Missing project scalar property: "+name);
  double value=Convert.ToDouble(c.Properties[name].Value,System.Globalization.CultureInfo.InvariantCulture);
  if(!double.IsFinite(value))throw new Exception(name+" must be finite");return value;
 }
 static double Position(SmartComponent c,string name){var x=Scalar(c,name);if(System.Math.Abs(x)>20)throw new Exception(name+" outside +/-20m configuration range");return x;}
 static double Height(SmartComponent c,string name){var x=Position(c,name);if(x<0)throw new Exception(name+" must be nonnegative");return x;}
 static double Yaw(SmartComponent c,string name){var x=Scalar(c,name);if(System.Math.Abs(x)>3600)throw new Exception(name+" outside +/-3600deg configuration range");return x*System.Math.PI/180;}
 static int Integer(SmartComponent c,string name){var x=Scalar(c,name);if(x!=System.Math.Truncate(x)||x<int.MinValue||x>int.MaxValue)throw new Exception(name+" must be an integer");return (int)x;}
 static int Get(SmartComponent c,string n)=>Convert.ToInt32(c.IOSignals[n].Value);
 static void Set(SmartComponent c,string n,int value){var s=c.IOSignals[n];var v=Convert.ChangeType(value,s.GetValueType());if(!Equals(s.Value,v))s.Value=v;}
 static void Prop(SmartComponent c,string n,object value){if(c.Properties.Contains(n))c.Properties[n].Value=value;}
 static void Event(SmartComponent c,string type,object data){if(!c.StateCache.ContainsKey("Events"))c.StateCache["Events"]=new List<object>();((List<object>)c.StateCache["Events"]).Add(new{simulationTimeMs=Simulator.CurrentTime,type,data});Prop(c,"LastEvent",type);}
 static void Fault(SmartComponent c,string message){if(Get(c,"Fault")!=0)return;Prop(c,"FaultReason",message);Set(c,"Fault",1);Event(c,"FAULT",message);}
 sealed class State{
  public double PitchX,PitchY,BoxCentreY,BoxDatumZ; public required Station Station;public required Part Tool;public required Mechanism Robot;public GraphicComponent? Pipe;
  public HashSet<int> Placed=new();public GraphicComponent? Gasket;public int Active;public bool Attached,Mid,Running,RequestLatch,ResetLatch,Busy;
  public int FeedSign=1,FeedAxis;public double FeedDistance,FeedSpeed,SourceX,SourceY,SourceZ,SourceYaw;
  public Matrix4 Middle,BoxShift;public int GripEnd;public Matrix4 Source;public long Checks;public double MinimumToolClearance=double.MaxValue;
  public bool InsertPending, Inserting, AssemblyDone; public double InsertStartMs; public int InsertSample;
  public List<TraceLine> TraceLines=new();public List<object> TraceSamples=new();public string TraceKey="";
  public bool Feeding;public double FeedStartMs,BeltTravel,FeedBaseTravel;public int FeedSample;
  public TemporaryGraphic? LiveTrace;public Vector3? LastLivePoint;public bool FirstTrailStep=true;
  public Dictionary<string,object> Trail=new();
 }
 sealed class TraceLine{public int Mode;public List<Vector3> Points=new();}
 const string TrailGroup="MA6212_TravelledTCP";
 static void HideSavedTrace(Station s){
  foreach(var g in s.GraphicComponents.Where(g=>g.Name=="MA_TCPTrace_Actual"||g.Name=="MA_TCPTrace_Complete"))g.Visible=false;
 }
 static void ClearOwnedTrail(Station s){
  for(int i=s.TemporaryGraphics.Count-1;i>=0;i--)if(s.TemporaryGraphics[i].GroupLabel==TrailGroup)s.TemporaryGraphics.Remove(s.TemporaryGraphics[i]);
 }
 static void TrailError(State st,Exception error){st.Trail["error"]=error.ToString();}
 static void BindViews(State st){
  try{
   foreach(var view in GraphicControl.GetAllGraphicControls().Where(v=>!v.IsDisposed&&v.RootObject==st.Station)){
    void Bind(){try{if(!view.IsDisposed&&view.RootObject==st.Station){if(!ReferenceEquals(view.TemporaryGraphics,st.Station.TemporaryGraphics))view.TemporaryGraphics=st.Station.TemporaryGraphics;st.Trail["boundViewCount"]=Convert.ToInt32(st.Trail["boundViewCount"])+1;}}catch(Exception error){TrailError(st,error);}}
    if(view.InvokeRequired){if(view.IsHandleCreated)view.BeginInvoke((System.Action)Bind);else throw new InvalidOperationException("Station graphics view has no UI handle yet.");}else Bind();
   }
  }catch(Exception error){TrailError(st,error);}
 }
 static void Trace(SmartComponent c,State st){
  // This callback is after the virtual-controller step and robot motion. No planned/future points are drawn.
  if(st.FirstTrailStep){
   try{ClearOwnedTrail(st.Station);HideSavedTrace(st.Station);st.Robot.TraceTCP=false;st.FirstTrailStep=false;st.Trail["startedWithoutPriorTrail"]=true;}catch(Exception error){TrailError(st,error);}
  }
  var mode=st.Attached?st.GripEnd:0;var key=st.Active+"_"+mode;var tcp=st.Tool.Transform.GlobalMatrix*T(0,0,.22);
  if(st.TraceLines.Count==0||st.TraceKey!=key){st.TraceLines.Add(new TraceLine{Mode=mode});st.TraceKey=key;}
  var line=st.TraceLines.Last();var pos=tcp.Translation;if(line.Points.Count>0&&(line.Points.Last()-pos).Length()<.002)return;
  line.Points.Add(pos);double now=Simulator.CurrentTime;st.TraceSamples.Add(new{simulationTimeMs=now,part=st.Active,mode,tcp=tcp.Elements});
  st.Trail["sampleCount"]=st.TraceSamples.Count;st.Trail["lastSimulationTimeMs"]=now;
  if(st.TraceSamples.Count==1)st.Trail["firstSimulationTimeMs"]=now;
  if(!string.IsNullOrEmpty(Convert.ToString(st.Trail["error"])))return;
  try{
   var color=mode==1?Color.Red:mode==2?Color.LimeGreen:Color.RoyalBlue;
   double distance=st.LastLivePoint.HasValue?(pos-st.LastLivePoint.Value).Length():0;
   if(st.LiveTrace==null||st.LiveTrace.IsDeleted){
    st.LiveTrace=st.Station.TemporaryGraphics.DrawTrace(pos,3,500);st.LiveTrace.GroupLabel=TrailGroup;
    st.LiveTrace.Topmost=true;st.LiveTrace.Pickable=false;st.LiveTrace.Visible=true;st.LiveTrace.Color=color;
   }else if(distance>=.002)st.LiveTrace.ContinueTrace(pos,color,false);
   if(!st.LastLivePoint.HasValue||distance>=.002){
    st.Trail["renderedPointCount"]=Convert.ToInt32(st.Trail["renderedPointCount"])+1;
    st.Trail["totalLengthM"]=Convert.ToDouble(st.Trail["totalLengthM"])+distance;st.LastLivePoint=pos;
   }
   st.Station.TemporaryGraphics.Update();
  }catch(Exception error){TrailError(st,error);}
 }
 static void SaveTrace(SmartComponent c,State st){
  var old=st.Station.GraphicComponents.SingleOrDefault(x=>x.Name=="MA_TCPTrace_Actual");if(old!=null)st.Station.GraphicComponents.Remove(old);
  var p=new Part{Name="MA_TCPTrace_Actual",Detectable=false,Visible=true};st.Station.GraphicComponents.Add(p);int n=0;
  foreach(var line in st.TraceLines.Where(l=>l.Points.Count>1)){var b=Body.CreatePolyLine(line.Points.ToArray());b.Name="Actual_TCP_segment_"+(++n);b.Color=line.Mode==1?Color.Red:line.Mode==2?Color.LimeGreen:Color.RoyalBlue;p.Bodies.Add(b);}
  c.StateCache["TCPTraceSamples"]=st.TraceSamples;c.StateCache["TCPTraceSegmentCount"]=n;
 }
 static State StateOf(SmartComponent c)=>(State)c.StateCache["Runtime"];
 public override void OnInitialize(SmartComponent c){c.CanBeSimulated=true;c.PerInstanceCodeBehind=true;c.StateCache["CodeVersion"]="Project";
  foreach(var pair in new[]{("BoxPitchX",.27),("BoxPitchY",.37),("BoxCentreY",.95),("BoxDatumZ",.4615)})if(!c.Properties.Contains(pair.Item1))c.Properties.Add(new DynamicProperty(pair.Item1,"System.Double"){Value=pair.Item2});
  if(!c.Properties.Contains("SourceX"))c.Properties.Add(new DynamicProperty("SourceX","System.Double"){Value=-0.75});
  if(!c.Properties.Contains("SourceY"))c.Properties.Add(new DynamicProperty("SourceY","System.Double"){Value=0.01});
  if(!c.Properties.Contains("SourceZ"))c.Properties.Add(new DynamicProperty("SourceZ","System.Double"){Value=0.5075});
  if(!c.Properties.Contains("SourceYawDeg"))c.Properties.Add(new DynamicProperty("SourceYawDeg","System.Double"){Value=90.0});
  if(!c.Properties.Contains("MiddleX"))c.Properties.Add(new DynamicProperty("MiddleX","System.Double"){Value=0.73});
  if(!c.Properties.Contains("MiddleY"))c.Properties.Add(new DynamicProperty("MiddleY","System.Double"){Value=-0.06});
  if(!c.Properties.Contains("MiddleZ"))c.Properties.Add(new DynamicProperty("MiddleZ","System.Double"){Value=0.5346303078757695});
  if(!c.Properties.Contains("MiddleYawDeg"))c.Properties.Add(new DynamicProperty("MiddleYawDeg","System.Double"){Value=0.0});
  if(!c.Properties.Contains("BoxXShift"))c.Properties.Add(new DynamicProperty("BoxXShift","System.Double"){Value=0.0});
  if(!c.Properties.Contains("BoxYShift"))c.Properties.Add(new DynamicProperty("BoxYShift","System.Double"){Value=0.0});
  if(!c.Properties.Contains("BoxZShift"))c.Properties.Add(new DynamicProperty("BoxZShift","System.Double"){Value=0.0});
  if(!c.Properties.Contains("FeedAxis"))c.Properties.Add(new DynamicProperty("FeedAxis","System.Int32"){Value=0});
  if(!c.Properties.Contains("FeedDirectionSign"))c.Properties.Add(new DynamicProperty("FeedDirectionSign","System.Int32"){Value=1});
  if(!c.Properties.Contains("FeedDistance_m"))c.Properties.Add(new DynamicProperty("FeedDistance_m","System.Double"){Value=0.45});
  if(!c.Properties.Contains("FeedSpeed_mps"))c.Properties.Add(new DynamicProperty("FeedSpeed_mps","System.Double"){Value=0.5});
 }
 public override void OnSimulationStart(SmartComponent c){
  var s=(Station)c.ContainingProject;var tool=(Part)s.GraphicComponents.Single(g=>g.Name=="MA_SlimVacuum");
  var robot=s.VirtualControllers.SelectMany(v=>v.MechanicalUnits.Cast<RsMechanicalUnit>()).Single(u=>u.Name=="ROB_1").Mechanism;
  var st=new State{PitchX=Scalar(c,"BoxPitchX"),PitchY=Scalar(c,"BoxPitchY"),BoxCentreY=Scalar(c,"BoxCentreY"),BoxDatumZ=Scalar(c,"BoxDatumZ"),Station=s,Tool=tool,Robot=robot,Running=true,
   SourceX=Position(c,"SourceX"),SourceY=Position(c,"SourceY"),SourceZ=Height(c,"SourceZ"),SourceYaw=Yaw(c,"SourceYawDeg"),
   Middle=T(Position(c,"MiddleX"),Position(c,"MiddleY"),Height(c,"MiddleZ"))*Z(Yaw(c,"MiddleYawDeg"))*Flat,
   BoxShift=T(Position(c,"BoxXShift"),Position(c,"BoxYShift"),Position(c,"BoxZShift")),
   FeedAxis=Integer(c,"FeedAxis"),FeedSign=Integer(c,"FeedDirectionSign"),FeedDistance=Scalar(c,"FeedDistance_m"),FeedSpeed=Scalar(c,"FeedSpeed_mps")};
  if(st.FeedSign!=1&&st.FeedSign!=-1)throw new Exception("FeedDirectionSign must be +1 or -1");
  if(st.FeedAxis!=0&&st.FeedAxis!=1)throw new Exception("FeedAxis must be 0(X) or 1(Y)");
  if(st.FeedDistance<=0||st.FeedDistance>10)throw new Exception("FeedDistance_m must be >0 and <=10m");
  if(st.FeedSpeed<=0||st.FeedSpeed>10)throw new Exception("FeedSpeed_mps must be >0 and <=10m/s");
  c.StateCache["Runtime"]=st;c.StateCache["Events"]=new List<object>();
  st.Trail=new Dictionary<string,object>{{"sampleCount",0},{"renderedPointCount",0},{"firstSimulationTimeMs",-1.0},{"lastSimulationTimeMs",-1.0},{"totalLengthM",0.0},{"lineWidthPixels",3},{"retentionLengthM",500.0},{"boundViewCount",0},{"recording",true},{"startedWithoutPriorTrail",false},{"error",""},{"source","SmartComponent.OnSimulationStepEndAsync"},{"externalAddInRequired",false}};
  c.StateCache["Trail"]=st.Trail;
  try{ClearOwnedTrail(s);HideSavedTrace(s);robot.ClearTrace();robot.TraceTCP=false;}catch(Exception error){TrailError(st,error);}
  BindViews(st);
  foreach(var n in new[]{"Attached","Contact","Ready","MidOccupied","SlotOccupied","Fault","ResetDone","Echo0","Echo1","Echo2"})Set(c,n,0);
  if(s.Attachments.Any(a=>a.AttachmentParent==tool)){Fault(c,"Workpiece remains attached; explicit recovery required");return;}
  Prop(c,"AssemblyState",0);Prop(c,"AssemblyProgress",0.0);Prop(c,"ConveyorMoving",0);Prop(c,"FeedProgress",0.0);Prop(c,"BeltTravel_m",0.0);
  Event(c,"SIMULATION_START",new{robot=robot.Name,tool=tool.Name,assembly=typeof(CellLogic).Assembly.FullName,feedDistanceM=st.FeedDistance,feedSpeedMps=st.FeedSpeed,worldFeedAxis=st.FeedAxis==0?"X":"Y",feedDirectionSign=st.FeedSign,sourceNominal=new[]{st.SourceX,st.SourceY,st.SourceZ},sourceYawRad=st.SourceYaw,middleMatrix=st.Middle.Elements,boxShiftMatrix=st.BoxShift.Elements,mode="Stop-and-go feed; stationary pickup"});
 }
 public override void OnSimulationStop(SmartComponent c){if(c.StateCache.TryGetValue("Runtime",out var value)){var st=(State)value;st.Running=false;SaveTrace(c,st);
  st.Trail["recording"]=false;st.Trail["nativeSavedSegments"]=c.StateCache["TCPTraceSegmentCount"];
  try{ClearOwnedTrail(st.Station);st.Station.TemporaryGraphics.Update();}catch(Exception error){TrailError(st,error);}
  Event(c,"SIMULATION_STOP",new{st.Active,st.Attached,placed=st.Placed.Order().ToArray(),st.Checks,st.MinimumToolClearance});}}
 public override double QuerySimulationStep(SmartComponent c,double previousTime)=>24;
 public override Task OnSimulationStepEndAsync(SmartComponent c,double simulationTime){Evaluate(c);if(c.StateCache.TryGetValue("Runtime",out var value)){var st=(State)value;if(st.Running)Trace(c,st);}return Task.CompletedTask;}
 public override void OnIOSignalValueChanged(SmartComponent c,IOSignal changedSignal){if(changedSignal.IsInput)Evaluate(c);}
 void Evaluate(SmartComponent c){
  if(!c.StateCache.TryGetValue("Runtime",out var value))return;var st=(State)value;if(!st.Running||st.Busy)return;st.Busy=true;
  try{
   if(Get(c,"Reset")!=0&&!st.ResetLatch){
    st.ResetLatch=true;if(st.Attached){Fault(c,"Reset refused while attached");return;}
        foreach(var gasket in st.Station.GraphicComponents.Where(g=>g.Name.StartsWith("MA_Gasket_"))){foreach(var relation in st.Station.Attachments.Where(a=>a.AttachmentChild==gasket).ToArray()){if(relation.AttachmentParent is Part parent){var world=gasket.Transform.GlobalMatrix;parent.Detach((IAttachableChild)gasket);gasket.Transform.GlobalMatrix=world;}}gasket.Visible=false;}
    st.InsertPending=st.Inserting=st.AssemblyDone=false;st.Gasket=null;st.Placed.Clear();st.Active=0;st.Mid=false;st.Pipe=null;st.RequestLatch=false;st.Feeding=false;st.BeltTravel=0;
    Prop(c,"AssemblyState",0);Prop(c,"AssemblyProgress",0.0);Prop(c,"ConveyorMoving",0);Prop(c,"FeedProgress",0.0);MoveBeltMarks(st,0);
    foreach(var p in st.Station.GraphicComponents.Where(p=>p.Name.StartsWith("MA_Elbow_")))p.Visible=false;
    foreach(var n in new[]{"Attached","Contact","Ready","MidOccupied","SlotOccupied","Fault","Echo0","Echo1","Echo2"})Set(c,n,0);
    Prop(c,"FaultReason","");Prop(c,"Completed",0);Set(c,"ResetDone",1);Event(c,"EMPTY_NEW_BOX_RESET",new{});
   }
   if(Get(c,"Reset")==0){st.ResetLatch=false;Set(c,"ResetDone",0);}
   if(Get(c,"Fault")!=0)return;
   int id=Get(c,"Id0")+2*Get(c,"Id1")+4*Get(c,"Id2");
   if(Get(c,"VisionRequest")==0){st.RequestLatch=false;Set(c,"Ready",0);}
   else if(!st.RequestLatch){
    st.RequestLatch=true;
    if(id<1||id>6||st.Attached||st.Mid||st.Feeding||st.Placed.Contains(id)){Fault(c,"Vision transaction rejected: ID/recovery/occupancy");return;}
    st.InsertPending=st.Inserting=st.AssemblyDone=false;Prop(c,"AssemblyState",0);Prop(c,"AssemblyProgress",0.0);st.Gasket=null;st.Active=id;st.Source=T(st.SourceX-DY[id-1]/1000,st.SourceY+DX[id-1]/1000,st.SourceZ)*Z(st.SourceYaw)*Flat;
    var name="MA_Elbow_"+id.ToString("00");var pipe=st.Station.GraphicComponents.FirstOrDefault(p=>p.Name==name);
    if(pipe==null){pipe=st.Station.GraphicComponents.Single(p=>p.Name=="MA_Elbow_01").CopyInstance();pipe.Name=name;st.Station.GraphicComponents.Add(pipe);}
    pipe.Visible=true;pipe.Transform.Matrix=FeedShift(st,-st.FeedDistance)*st.Source;st.Pipe=pipe;Set(c,"SlotOccupied",0);Set(c,"Ready",0);
    st.Feeding=true;st.FeedStartMs=Simulator.CurrentTime;st.FeedBaseTravel=st.BeltTravel;st.FeedSample=-1;Prop(c,"ConveyorMoving",1);Prop(c,"FeedProgress",0.0);
    Event(c,"CONVEYOR_FEED_START",new{id,startMatrix=pipe.Transform.GlobalMatrix.Elements,targetMatrix=st.Source.Elements,distanceM=st.FeedDistance,speedMps=st.FeedSpeed,worldFeedAxis=st.FeedAxis==0?"X":"Y",feedDirectionSign=st.FeedSign});
   }
   if(st.Pipe==null)return;
   if(st.Feeding){
    var elapsed=System.Math.Max(0,(Simulator.CurrentTime-st.FeedStartMs)/1000.0);
    var distance=System.Math.Min(st.FeedDistance,elapsed*st.FeedSpeed);var progress=distance/st.FeedDistance;
    st.Pipe.Transform.Matrix=FeedShift(st,-st.FeedDistance+distance)*st.Source;st.BeltTravel=st.FeedBaseTravel+distance;
    MoveBeltMarks(st,st.BeltTravel);Prop(c,"FeedProgress",progress);Prop(c,"BeltTravel_m",st.BeltTravel);
    int sample=(int)System.Math.Floor(progress*4);
    if(sample!=st.FeedSample){st.FeedSample=sample;Event(c,"CONVEYOR_FEED_SAMPLE",new{id=st.Active,progress,matrix=st.Pipe.Transform.GlobalMatrix.Elements,beltTravelM=st.BeltTravel,ready=Get(c,"Ready")});}
    // The supported workpiece intentionally rests on the belt. Check feed route
    // against robot/tool and other station fixtures, not its supporting belt/marks.
    foreach(var o in st.Station.GraphicComponents.Where(g=>g.Visible&&(g==st.Robot||g==st.Tool||g.Name=="MA_Interim"||g.Name=="MA_PackingBox"||g.Name.EndsWith("Stand")))){
     st.Checks++;if(CollisionDetector.CheckCollision(st.Pipe,o,0)==CollisionType.Collision){Prop(c,"ConveyorMoving",0);Fault(c,"Conveyor feed collision: "+o.Name);return;}
    }
    if(progress<1)return;
    st.Feeding=false;st.Pipe.Transform.Matrix=st.Source;Prop(c,"ConveyorMoving",0);
    Set(c,"Echo0",st.Active&1);Set(c,"Echo1",(st.Active>>1)&1);Set(c,"Echo2",(st.Active>>2)&1);Set(c,"Ready",1);
    Event(c,"CONVEYOR_ARRIVED",new{id=st.Active,matrix=st.Pipe.Transform.GlobalMatrix.Elements,feedSeconds=elapsed});
    Event(c,"VISION_POSE_COMMITTED",new{id=st.Active,dxMm=-DY[st.Active-1],dyMm=DX[st.Active-1],cameraDxMm=DX[st.Active-1],cameraDyMm=DY[st.Active-1],matrix=st.Source.Elements});
   }
   var tcp=st.Tool.Transform.GlobalMatrix*T(0,0,.22);
   
   // Face-contact gasket assembly dwell: zero axial travel, assumed2s; no force/deformation model.
   // Start only after the actual robot/tool clears the first contact by 260 mm.
   var insertion=st.Pipe.Transform.GlobalMatrix*Top;
   if(st.InsertPending&&!st.Inserting&&(tcp.Translation-insertion.Translation).Length()>.26){
    st.Inserting=true;st.InsertStartMs=Simulator.CurrentTime;st.InsertSample=-1;st.Gasket!.Transform.GlobalMatrix=insertion*T(0,0,-.005);st.Gasket.Visible=true;
    Prop(c,"AssemblyState",1);Event(c,"GASKET_INSERT_START",new{st.Active,clearanceM=(tcp.Translation-insertion.Translation).Length(),travelM=0.0,durationS=2.0,operation="FACE_CONTACT_ASSEMBLY_DWELL",note="Legacy INSERT event name; gasket stays flush with pipe end throughout"});
   }
   if(st.Inserting){
    double q=System.Math.Min(1,(Simulator.CurrentTime-st.InsertStartMs)/2000.0);
    st.Gasket!.Transform.GlobalMatrix=insertion*T(0,0,-.005);Prop(c,"AssemblyProgress",q);
    int sample=(int)System.Math.Floor(q*4);if(sample!=st.InsertSample){st.InsertSample=sample;Event(c,"GASKET_INSERT_SAMPLE",new{st.Active,progress=q,matrix=st.Gasket.Transform.GlobalMatrix.Elements});}
    foreach(var moving in new GraphicComponent[]{st.Robot,st.Tool}){st.Checks++;if(CollisionDetector.CheckCollision(st.Gasket,moving,0)==CollisionType.Collision){Fault(c,"Insertion gasket collision: "+moving.Name);return;}}
    if(q>=1){
     if(st.Pipe is not Part pipePart||!pipePart.Attach((IAttachableChild)st.Gasket,false,Matrix4.Identity)){Fault(c,"Gasket assembly attachment failed");return;}
     st.Inserting=st.InsertPending=false;st.AssemblyDone=true;Prop(c,"AssemblyState",2);
     Event(c,"GASKET_ASSEMBLY_CONFIRMED",new{st.Active,gasket=st.Gasket.Name,matrix=st.Gasket.Transform.GlobalMatrix.Elements,note="Face-contact assembly dwell, zero axial travel; no force, friction or deformation model"});
    }
   }
   var desired=st.Pipe.Transform.GlobalMatrix*(st.Mid?Second:First);
   bool contact=(!st.Mid||st.AssemblyDone)&&(tcp.Translation-desired.Translation).Length()<.0015&&tcp.GetAxisVector(Axis.Z).Dot(desired.GetAxisVector(Axis.Z))>System.Math.Cos(System.Math.PI/90);
   Set(c,"Contact",contact?1:0);
   if(Get(c,"Vacuum")!=0&&!st.Attached){
    if(!contact)return;
    if(!st.Tool.Attach((IAttachableChild)st.Pipe,false,Matrix4.Identity)){Fault(c,"Actual scene Attach returned false");return;}
    st.Attached=st.Station.Attachments.Any(a=>a.AttachmentParent==st.Tool&&a.AttachmentChild==st.Pipe);
    if(!st.Attached){Fault(c,"Attachment relation not present after Attach");return;}
    st.GripEnd=st.Mid?2:1;st.Mid=false;Set(c,"MidOccupied",0);Set(c,"Attached",1);
    Event(c,"ATTACH_CONFIRMED",new{st.Active,st.GripEnd,tcp=tcp.Elements,pipe=st.Pipe.Transform.GlobalMatrix.Elements});
   }
   if(Get(c,"Vacuum")==0&&st.Attached){
    var world=st.Pipe.Transform.GlobalMatrix;
    if(!st.Tool.Detach((IAttachableChild)st.Pipe)){Fault(c,"Actual scene Detach failed");return;}
    st.Pipe.Transform.GlobalMatrix=world;st.Attached=false;Set(c,"Attached",0);
        if(st.GripEnd==1&&PoseNear(world,st.Middle)){
     var gasket=st.Station.GraphicComponents.Single(g=>g.Name=="MA_Gasket_"+st.Active.ToString("00"));gasket.Transform.GlobalMatrix=world*Top*T(0,0,-.005);gasket.Visible=false;
     st.Gasket=gasket;st.InsertPending=true;st.AssemblyDone=false;Prop(c,"AssemblyState",0);
     st.Mid=true;Set(c,"MidOccupied",1);Event(c,"MIDDLE_RELEASE_CONFIRMED",new{st.Active,matrix=world.Elements});}
    else if(st.GripEnd==2&&PoseNear(world,Box(st,st.Active))&&!st.Placed.Contains(st.Active)){st.Placed.Add(st.Active);Set(c,"SlotOccupied",1);Prop(c,"Completed",st.Placed.Count);Event(c,"BOX_RELEASE_CONFIRMED",new{st.Active,matrix=world.Elements});}
    else Fault(c,"Release pose or sequence invalid; no box index advance");
   }
   if(st.Attached&&!st.Station.Attachments.Any(a=>a.AttachmentParent==st.Tool&&a.AttachmentChild==st.Pipe)){Set(c,"Attached",0);Fault(c,"Attachment feedback lost while vacuum requested");return;}
   // Real SDK geometry checks after each 24 ms virtual step. Contact pairs are scoped below.
   foreach(var o in st.Station.GraphicComponents.Where(g=>g.Visible&&(g.Name=="MA_Conveyor"||g.Name=="MA_Interim"||g.Name=="MA_PackingBox"||g.Name.EndsWith("Stand")||(g.Name.StartsWith("MA_Elbow_")&&st.Placed.Contains(int.Parse(g.Name[^2..]))&&g!=st.Pipe)))){
    foreach(var moving in new GraphicComponent[]{st.Robot,st.Tool}){
     st.Checks++;if(moving==st.Tool&&o.Name=="MA_Interim"){var distance=CollisionDetector.MinimumDistance(moving,o,out var pa,out var pb);st.MinimumToolClearance=System.Math.Min(st.MinimumToolClearance,distance);}if(CollisionDetector.CheckCollision(moving,o,0)==CollisionType.Collision){Fault(c,"Collision: "+moving.Name+" / "+o.Name);return;}
    }
    if(st.Attached){bool expected=(o.Name=="MA_Conveyor"||o.Name=="MA_SourceCradleStand")&&PoseNear(st.Pipe.Transform.GlobalMatrix,st.Source)||(o.Name=="MA_Interim"||o.Name=="MA_MiddleCradleStand")&&PoseNear(st.Pipe.Transform.GlobalMatrix,st.Middle)||o.Name=="MA_BoxBottomStand"&&PoseNear(st.Pipe.Transform.GlobalMatrix,Box(st,st.Active));
     st.Checks++;if(!expected&&CollisionDetector.CheckCollision(st.Pipe,o,0)==CollisionType.Collision){Fault(c,"Carried pipe collision: "+o.Name);return;}
    }
   }
  }catch(Exception ex){Fault(c,ex.ToString());}
  finally{st.Busy=false;}
 }
 static void MoveBeltMarks(State st,double travel){
  // The configured X-axis tray uses25 native markers across Y; frame stays fixed.
  const double left=-1.48,span=.95,pitch=.038;
  foreach(var mark in st.Station.GraphicComponents.Where(g=>g.Name.StartsWith("MA_BeltMark_"))){
   var i=int.Parse(mark.Name[^2..]);var x=left+(((i*pitch+st.FeedSign*travel)%span+span)%span);mark.Transform.Matrix=T(x,st.SourceY,.4001);
  }
  // Native cylinder axes are installed along Y using Rx(pi/2). Rotation is local
  // about the cylinder Z axis. Travel is updated only during the active feed.
  foreach(var roller in st.Station.GraphicComponents.Where(g=>g.Name.StartsWith("MA_Roller_"))){
   var i=int.Parse(roller.Name[^2..]);roller.Transform.Matrix=T(-1.4+i*.1,1.10,.307)*new Matrix4(Vector3.XVector,System.Math.PI/2)*Z(-st.FeedSign*travel/.025);
  }
 }
 static bool PoseNear(Matrix4 a,Matrix4 b)=>(a.Translation-b.Translation).Length()<.004&&a.Quaternion.Angle(b.Quaternion)<.05;
}



