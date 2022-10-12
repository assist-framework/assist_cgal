#pragma once

#include <ros2/flow/BaseObject.h>
#include <ros2/flow/data/DataCallback.h>
#include <ros2/flow/data/DataFileName.h>
#include <ros2/flow/data/Data.h>
#include <ros2/flow/type/Quat.h>
#include <ros2/flow/type/Vec.h>
#include <ros2/flow/type/vector.h>
#include <ros2/flow/type/fixed_array.h>

namespace ros2::cgal
{

////////////////////////////////// DECLARATION /////////////////////////////////////////////////////
class  MeshExporter : public flow::BaseObject
{
public:
    Data<std::string> d_fileFormat; ///< File format to use
    Data<std::string> d_filename; ///< File format to use
    Data<std::vector<Vec3d> > d_position; ///< points position (will use points from topology or mechanical state if this is empty)
    Data<std::vector<Vec2u> > d_edges; ///< write edge topology
    Data<std::vector<Vec2u> > d_triangles; ///< write triangle topology
    Data<std::vector<Vec4u> > d_quads; ///< write quad topology
    Data<std::vector<Vec4u> > d_tetras; ///< write tetra topology
    Data<std::vector<Vec8u> > d_hexas; ///< write hexa topology

    DataCallback c_write; ///< write hexa topology


    MeshExporter();
    ~MeshExporter();

    void write() ;

    bool writeMesh();
    bool writeMeshVTKXML();
    bool writeMeshVTK();
};

} // namespace sofa::component::_meshexporter_

