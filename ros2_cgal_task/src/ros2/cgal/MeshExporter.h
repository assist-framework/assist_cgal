#pragma once

#include <ros2/flow/model/Base.h>
#include <ros2/flow/model/TaskNode.h>
#include <ros2/flow/type/FileName.h>
#include <ros2/flow/type/Quat.h>
#include <ros2/flow/type/Vec.h>
#include <ros2/flow/type/vector.h>
#include <ros2/flow/type/fixed_array.h>
#include <ros2/flow/type/vector.h>


namespace ros2::cgal
{

////////////////////////////////// DECLARATION /////////////////////////////////////////////////////
class  MeshExporter : public flow::TaskNode
{
public:
    flow::Params<std::string> d_fileFormat; ///< File format to use
    flow::Params<std::string> d_filename; ///< File format to use
    flow::DataLinkIn<std::vector<Vec3d> > d_position; ///< points position (will use points from topology or mechanical state if this is empty)
    flow::DataLinkIn<std::vector<Vec2u> > d_edges; ///< write edge topology
    flow::DataLinkIn<std::vector<Vec2u> > d_triangles; ///< write triangle topology
    flow::DataLinkIn<std::vector<Vec4u> > d_quads; ///< write quad topology
    flow::DataLinkIn<std::vector<Vec4u> > d_tetras; ///< write tetra topology
    flow::DataLinkIn<std::vector<Vec8u> > d_hexas; ///< write hexa topology

    MeshExporter();
    ~MeshExporter() = default;

    virtual void execute() override;


    void write() ;

    bool writeMesh();
    bool writeMeshVTKXML();
    bool writeMeshVTK();
};

} // namespace sofa::component::_meshexporter_

