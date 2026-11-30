#2D FEA Truss Solver Built via the Direct Stiffness Method in Python

#Importing modules
import numpy as np
import matplotlib.pyplot as plt
import tabulate as tab

#Defining datatypes
node_coords={}
members={}
node_dofs={}
fixed_dofs=[]

#Defining functions
def element_stiff_solver(mem_id,members):
    L=members[mem_id]["Length"]
    A=members[mem_id]["CSA"]
    E=members[mem_id]["Young's Modulus"]
    c=members[mem_id]["cos Value"]
    s=members[mem_id]["sin Value"]
    matrix=np.array([[c**2,c*s,-c**2,-c*s],[c*s,s**2,-c*s,-s**2],[-c**2,-c*s,c**2,c*s],[-c*s,-s**2,c*s,s**2]])
    ele_matrix=(A*E*matrix)/L
    return ele_matrix

def add_to_global(start_node,end_node,ele_matrix,global_stiff):
    L1=list(node_dofs[start_node]+node_dofs[end_node])
    for i in range(4):
        for j in range(4):
            x=L1[i]
            y=L1[j]
            global_stiff[x,y]+=ele_matrix[i,j]

def elongation(U,members,matrix1):
    for i in members:
        num=ord(i)-65
        c=members[i]["cos Value"]
        s=members[i]["sin Value"]
        factor=np.array([-c,-s,c,s])
        n1=members[i]["Start Node"]
        n2=members[i]["End Node"]
        d1=node_dofs[n1]
        d2=node_dofs[n2]
        ele_u=np.array([[U[d1[0],0]],[U[d1[1],0]],[U[d2[0],0]],[U[d2[1],0]]])
        del_l=(factor@ele_u)
        matrix1[num,0]=del_l[0]
        members[i]["Elongation"]=del_l[0]
    return matrix1

def internal_forces(members):
    L2=[]
    L3=[]
    forces=[]
    for i in members:
        L1=members[i]["Length"]
        DL=members[i]["Elongation"]
        A1=members[i]["CSA"]
        E1=members[i]["Young's Modulus"]
        F=(A1*E1*DL)/L1
        forces.append(F)
    max_force=max([abs(i) for i in forces])
    tolerance=max_force*(1e-6) if max_force>(1e-5) else (1e-8)
    for i in forces:
        if abs(i)<=tolerance:
            L2.append(0)
            L3.append("Zero Force Member")
        elif i>0:
            L2.append(abs(i))
            L3.append("Tension")
        else:
            L2.append(abs(i))
            L3.append("Compression")
    return L2,L3

def reaction_forces(global_stiff,U,ext_forces):
    dot=np.dot(global_stiff,U)
    r_force=dot-ext_forces
    return r_force

#Collecting details of nodes
print("--- 2D Truss Solver Using FEA ---")
print()
node_num=int(input("Enter number of nodes in 2D truss: "))
print()
dof_num=node_num*2
ext_forces=np.zeros((dof_num,1))
count=0

while count!=node_num:
    count+=1
    node_id=count
    dof1=2*node_id-2
    dof2=2*node_id-1
    node_dofs[node_id]=(dof1,dof2)
    print("Node",node_id)
    print("--- Support Boundary Conditions Setup ---")
    print("Options: \n[1] Pinned \n[2] Roller X \n[3] Roller Y \n[4] Free Node")
    node_type=int(input("Enter node type: "))
    if node_type in (1,2,3,4):
        x_coord=float(input(f"Enter x coordinate of node {node_id}: "))
        y_coord=float(input(f"Enter y coordinate of node {node_id}: "))
        if (x_coord,y_coord)not in node_coords.values():
            x_force=float(input("Enter external horizontal force acting on node (Newton): "))
            y_force=float(input("Enter vertical force acting on node (Newton): "))
            print()
            node_coords[node_id]=(x_coord,y_coord)
            ext_forces[dof1,0]=x_force
            ext_forces[dof2,0]=y_force
            if node_type==1:
                fixed_dofs.append(dof1)
                fixed_dofs.append(dof2)
            elif node_type==2:
                fixed_dofs.append(dof2)
            elif node_type==3:
                fixed_dofs.append(dof1)
        else:
            print("Node coordinates are equal to a previous one...try again")
            print()
            count-=1
    else:
        print("Invalid node type..try again")
        print()
        count-=1
global_stiff=np.zeros((dof_num,dof_num))    

#Collecting details of members, calculating element stiffness matrices and plotting
member_num=int(input("Enter number of members in truss: "))
print()
count1=0
check=0

if member_num!=0:
    while count1!=member_num:
        count1+=1
        mem_id=chr(64+count1)
        print("Member",mem_id)
        node1=int(input("Enter start node ID of member: "))
        node2=int(input("Enter end node ID of member: "))
        if node1 in node_coords and node2 in node_coords and node1!=node2:
            area=float(input(f"Enter cross sectional area of member {mem_id} (m²): "))
            young_mod=float(input(f"Enter Young's Modulus of member {mem_id} (Pa): "))
            p1=node_coords[node1]
            p2=node_coords[node2]
            l1=np.array(p1)
            l2=np.array(p2)
            x_cds=[p1[0],p2[0]]
            y_cds=[p1[1],p2[1]]
            plt.plot(x_cds,y_cds,color="grey",marker="o",linewidth=3,zorder=1)
            length=np.linalg.norm(l2-l1)
            dx=x_cds[1]-x_cds[0]
            dy=y_cds[1]-y_cds[0]
            cos=dx/length
            sin=dy/length
            members[mem_id]={"Start Node":node1,"End Node":node2,"Length":length,"CSA":area,"Young's Modulus":young_mod,"cos Value":cos,"sin Value":sin}
            k=element_stiff_solver(mem_id,members)
            add_to_global(node1,node2,k,global_stiff)
        else:
            count1-=1
            print("Invalid member nodes...try again")
        print()
    xs=[]
    ys=[]
    for node_id,(x,y) in node_coords.items():
        plt.annotate(f"{node_id}",xy=(x,y),xytext=(-8,8),textcoords="offset points",fontsize=10,fontweight="bold",color="darkblue",zorder=2)
        xs.append(x)
        ys.append(y)
    span=max(max(xs)-min(xs),max(ys)-min(ys))
    if span==0:
        span=1
    max_force=np.max(np.abs(ext_forces))
    arrow_scale=(0.15*span)/max_force if max_force>0 else 1
    for node_id,(x,y) in node_coords.items():
        fx=ext_forces[2*node_id-2,0]
        fy=ext_forces[2*node_id-1,0]
        if fx!=0:
            dx=fx*arrow_scale
            plt.quiver(x,y,dx,0,angles="xy",scale_units="xy",scale=1,color="black",width=0.007,zorder=3)
            plt.annotate(f"{abs(fx):g} N",xy=(x+dx/2,y),xytext=(4,4),textcoords="offset points",color="black",fontsize=9,zorder=4)
        if fy != 0:
            dy=fy*arrow_scale
            plt.quiver(x,y,0,dy,angles="xy",scale_units="xy",scale=1,color="black",width=0.007,zorder=4)
            plt.annotate(f"{abs(fy):g} N",xy=(x,y + dy/2),xytext=(4,-4 if fy < 0 else 4),textcoords="offset points",color="black",fontsize=9,zorder=4)
    plt.axis("equal")
    plt.margins(0.25)
    plt.grid(True,linestyle="--",alpha=0.5)
    plt.title("Truss Structure")
    plt.show()
    
    dofs=list(range(dof_num))
    free_dofs=[i for i in dofs if i not in fixed_dofs]
    K=global_stiff[np.ix_(free_dofs, free_dofs)]
    F=ext_forces[free_dofs]
    if K.shape[0]>0 and np.linalg.det(K)!=0:
        u=np.linalg.solve(K,F)
        check=1
    else:
        print("The structural system is statically unstable or under-constrained.") 
else:
    print("Invalid member number")

#Displaying all forces and displacements of truss
if check==1:
    U=np.zeros((dof_num,1))
    for i in range(len(free_dofs)):
        U[free_dofs[i],0]=u[i,0]
    matrix1=np.zeros((member_num,1))
    DL=elongation(U,members,matrix1)
    print("\n--- Internal Forces and Elongation of Nodes ---")
    int_force,nature=internal_forces(members)
    mem_name=[i for i in members]
    details=[[mem_name[i],int_force[i],nature[i],DL[i,0]] for i in range(len(members))]
    print(tab.tabulate(details,headers=["Member Name", "Force Magnitude","Nature","Elongation"],tablefmt="grid"))
    reaction=reaction_forces(global_stiff,U,ext_forces)
    L_reaction=[reaction[i,0] for i in range(dof_num)]
    displacement=[]
    node_names=[]
    for i in range(dof_num):
        node_name=(i//2)+1
        if i%2==0:
            axis="X"
        else:
            axis="Y"
        name="Node "+str(node_name)+" ("+axis+")"
        node_names.append(name)
        displacement.append(U[i,0])
    print("\n--- Displacements of Nodes ---")        
    displacement_table =[[node_names[i],f"{displacement[i]:.6f} m",L_reaction[i]] for i in range(dof_num)]
    print("\n"+"="*40)
    print(tab.tabulate(displacement_table,headers=["Degree of Freedom", "Displacement Value","Reaction Force"],tablefmt="grid"))
    

   
