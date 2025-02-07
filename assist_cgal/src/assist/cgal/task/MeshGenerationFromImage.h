/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#pragma once

#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/TaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>
#include <assist/image/data/ImageData.h>
#include <assist/image/data/ImageTransform.h>
//#include <ros2/cimg/CImgData.h>


#include <CGAL/version.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Mesh_triangulation_3.h>
#include <CGAL/Mesh_complex_3_in_triangulation_3.h>
#include <CGAL/Mesh_criteria_3.h>
#include <CGAL/Labeled_image_mesh_domain_3.h>
#include <CGAL/Mesh_domain_with_polyline_features_3.h>
#include <CGAL/make_mesh_3.h>
#include <CGAL/refine_mesh_3.h>
#include <CGAL/Image_3.h>
#include <CGAL/Weighted_point_3.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/TaskPolicy.h>


//CGAL
typedef CGAL::Exact_predicates_inexact_constructions_kernel K;

namespace assist::cgal
{

using namespace assist::image;


class MeshGenerationFromImage : public core::TaskNode
{

public:

    typedef Vec3d Point;
    typedef Vec4u Tetra;
    typedef std::vector<Vec4u> SeqTetrahedra;
	// Domain
    // (we use exact intersection computation with Robust_intersection_traits_3)

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    typedef CGAL::Mesh_domain_with_polyline_features_3<CGAL::Labeled_image_mesh_domain_3<CGAL::Image_3,K> >    Mesh_domain;
#pragma GCC diagnostic pop

    typedef K::Point_3 Point3;

    typedef std::vector<Point3>	 Polyline;
    typedef std::list<Polyline>	 Polylines;

    // Triangulation
    typedef typename CGAL::Mesh_triangulation_3<Mesh_domain>::type Tr;
    typedef typename CGAL::Mesh_complex_3_in_triangulation_3<Tr,Mesh_domain::Corner_index,Mesh_domain::Curve_segment_index> C3t3;

    // Mesh Criteria
    typedef typename CGAL::Mesh_criteria_3<Tr> Mesh_criteria;
    typedef typename Mesh_criteria::Facet_criteria Facet_criteria;
    typedef typename Mesh_criteria::Cell_criteria Cell_criteria;

    typedef typename C3t3::Facet_iterator Facet_iterator;
    typedef typename C3t3::Cell_iterator Cell_iterator;

    typedef typename Tr::Finite_vertices_iterator Finite_vertices_iterator;
    typedef typename Tr::Vertex_handle Vertex_handle;
    typedef typename Tr::Point Point_3;
	typedef CGAL::Mesh_constant_domain_field_3<Mesh_domain::R,
                                           Mesh_domain::Index> Sizing_field;


public:
    MeshGenerationFromImage() ;
    virtual ~MeshGenerationFromImage() = default ;

    virtual void execute(core::TaskEvent *);


    //Inputs
    core::DataLinkIn< image::BaseImageData>   d_image; ///< image input
    core::DataLinkIn< image::ImageTransform > d_transform; ///< 12-param vector for trans, rot, scale, ...
    core::DataLinkIn<std::vector<Vec3d>>      d_features; ///< features (1D) that will be preserved in the mesh

    //Outputs
    core::DataLinkOut<std::vector<Vec3d> >   d_newX0; ///< New Rest position coordinates from the tetrahedral generation
    core::DataLinkOut<std::vector<Vec4u> >   d_tetrahedra; ///< List of tetrahedra
    core::DataLinkOut<std::vector<int> >     d_tetraDomain; ///< domain of each tetrahedron
    core::DataLinkOut<std::vector<double> >  d_outputCellData; ///< Output cell data
    core::DataLinkOut< std::vector<int> >    d_label; ///< label to be resized to a specific cellSize
    core::DataLinkOut< std::vector<double> > d_labelCellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh by label
    core::DataLinkOut< std::vector<double> > d_labelCellData; ///< 1D cell data by label

    //Parameters
    core::Params<double> d_edgeSize; ///< Edge size criterium (needed for polyline features
    core::Params<double> d_facetAngle; ///< Lower bound for the angle in degrees of the surface mesh facets
    core::Params<double> d_facetSize; ///< Uniform upper bound for the radius of the surface Delaunay balls
    core::Params<double> d_facetApproximation; ///< Upper bound for the center-center distances of the surface mesh facets
    core::Params<double> d_cellRatio; ///< Upper bound for the radius-edge ratio of the tetrahedra
    core::Params<double> d_cellSize; ///< Uniform upper bound for the circumradii of the tetrahedra in the mesh
    core::Params<bool> d_odt; ///< activate odt optimization
    core::Params<bool> d_lloyd; ///< activate lloyd optimization
    core::Params<bool> d_perturb; ///< activate perturb optimization
    core::Params<bool> d_exude; ///< activate exude optimization
    core::Params<int> d_odtMaxIt; ///< odt max iteration number
    core::Params<int> d_lloydMaxIt; ///< lloyd max iteration number
    core::Params<double> d_perturbMaxTime; ///< perturb maxtime
    core::Params<double> d_exudeMaxTime; ///< exude max time
    core::Params<int> d_ordering; ///< Output points and elements ordering (0 = none, 1 = longest bbox axis)
    core::Params<bool> d_frozen; ///< true to prohibit recomputations of the mesh


    // Display
//    Data<bool> d_drawTetras; ///< display generated tetra mesh

    std::vector<int> m_tetraDomainLabels;

};

} //cgal
