#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/vector.h>
#include <assist/core/type/fixed_array.h>
#include <assist/core/type/vector.h>

#include <assist/core/model/TaskPolicy.h>

namespace assist::cgal
{

////////////////////////////////// DECLARATION /////////////////////////////////////////////////////
class  MeshExporter : public core::TaskNode
{
public:
    core::Params<std::string> d_fileFormat; ///< File format to use
    core::Params<std::string> d_filename; ///< File format to use
    core::DataLinkIn<std::vector<Vec3d> > d_position; ///< points position (will use points from topology or mechanical state if this is empty)
    core::DataLinkIn<std::vector<Vec2u> > d_edges; ///< write edge topology
    core::DataLinkIn<std::vector<Vec2u> > d_triangles; ///< write triangle topology
    core::DataLinkIn<std::vector<Vec4u> > d_quads; ///< write quad topology
    core::DataLinkIn<std::vector<Vec4u> > d_tetras; ///< write tetra topology
    core::DataLinkIn<std::vector<Vec8u> > d_hexas; ///< write hexa topology

    MeshExporter();
    ~MeshExporter() = default;

    virtual void execute(core::TaskEvent *);


    void write() ;

    bool writeMesh();
    bool writeMeshVTKXML();
    bool writeMeshVTK();
};

} // namespace sofa::component::_meshexporter_

